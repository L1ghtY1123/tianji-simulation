"""M6 PhysX articulation driven only by the virtual controller mailbox."""
from functools import cache, partial
import json
import logging
from pathlib import Path
import signal
import threading
import time
from xml.etree import ElementTree

import numpy as np

from .controller import VirtualMarvinController
from .mailbox import PhysicsMailbox
from .scene_server import SceneServer

LOG = logging.getLogger(__name__)
OBSERVE = Path(__file__).resolve().parents[2] / 'resources/observe_pose.json'


class M6Drives:
    def __init__(self, articulation, mailbox, dt, urdf):
        self.robot, self.mailbox, self.dt = articulation, mailbox, dt
        names = articulation.dof_names
        joints = ElementTree.parse(urdf).getroot().findall('joint')
        movable = [joint for joint in joints if joint.get('type') == 'revolute']
        if {joint.get('name') for joint in movable} != set(names):
            raise ValueError(f'M6 USD articulation differs from its source URDF: {urdf}')
        arm_indices, hand_indices, multipliers, offsets = [], [], [], []
        by_parent = {j.find('parent').get('link'): j for j in movable if not j.get('name').startswith('grip')}
        for side in 'LR':
            link = 'Base_' + side
            indices = []
            while link in by_parent:
                joint = by_parent[link]
                indices.append(names.index(joint.get('name')))
                link = joint.find('child').get('link')
            if len(indices) != 7 or link != 'Link7_' + side:
                raise ValueError(f'M6 URDF arm {side} must connect seven joints to Link7_{side}')
            arm_indices.append(indices)
            driver = f'grip{side}_finger_joint'
            followers = [(j.get('name'), j.find('mimic')) for j in movable
                         if j.find('mimic') is not None and j.find('mimic').get('joint') == driver]
            hand_indices.append([names.index(driver), *(names.index(name) for name, _ in followers)])
            multipliers.append([1., *(float(m.get('multiplier', 1)) for _, m in followers)])
            offsets.append([0., *(float(m.get('offset', 0)) for _, m in followers)])
        self.arms, self.hands = np.array(arm_indices), np.array(hand_indices)
        self.multipliers, self.offsets = np.array(multipliers), np.array(offsets)
        self.lower, self.upper = [v.numpy()[0] for v in articulation.get_dof_limits()]
        self.position_gains = tuple(g.numpy()[0].copy() for g in articulation.get_dof_gains())
        self.applied_gains = [None, None]
        self.full_effort = articulation.get_dof_max_efforts().numpy()[0].copy()
        observe = json.loads(OBSERVE.read_text())
        self.observe = np.asarray([observe['A'], observe['B']])
        self.initial = np.zeros(len(names), np.float32)
        self.initial[self.arms] = np.radians(self.observe)
        if np.any(self.initial < self.lower) or np.any(self.initial > self.upper):
            raise ValueError('M6 joint range does not include the configured observation pose')
        self.reset()

    def reset(self):
        self.qref = self.initial.copy()
        self.vref = np.zeros_like(self.qref)
        self.last_torque = None
        self.robot.set_dof_positions(self.qref[None])
        self.robot.set_dof_velocities(self.vref[None])
        self.robot.set_dof_position_targets(self.qref[None])
        self.robot.set_dof_velocity_targets(self.vref[None])
        self.previous_angles = None
        return self.publish()

    def apply(self):
        targets, velocities, grips, torque, gains = self.mailbox.consume_drive_command()
        for side, indices in enumerate(self.arms):
            if gains[side] != self.applied_gains[side]:
                kp, kd = gains[side] or tuple(g[indices] for g in self.position_gains)
                self.robot.set_dof_gains(np.asarray(kp)[None], np.asarray(kd)[None],
                                         dof_indices=indices, update_default_gains=False)
                self.applied_gains[side] = gains[side]
            if targets[side] is not None:
                self.qref[indices] = np.radians(targets[side])
                self.vref[indices] = np.radians(velocities[side])
        drivers = self.hands[:, 0]
        closed = self.lower[drivers] + (1. - np.asarray(grips)) * (self.upper[drivers] - self.lower[drivers])
        self.qref[self.hands] = np.clip(closed[:, None] * self.multipliers + self.offsets, self.lower[self.hands], self.upper[self.hands])
        if torque != self.last_torque:
            efforts = self.full_effort[self.hands] * (np.asarray(torque)[:, None] / 100.)
            self.robot.set_dof_max_efforts(efforts.reshape(1, -1), dof_indices=self.hands.ravel())
            self.last_torque = torque
        self.robot.set_dof_position_targets(self.qref[None])
        self.robot.set_dof_velocity_targets(self.vref[None])

    def publish(self):
        q = self.robot.get_dof_positions().numpy()[0]
        angles = np.degrees(q[self.arms])
        # The controller reports encoder speed. PhysX solver velocities can be nonzero
        # at an unchanged constrained coordinate, especially for the nested M6 links.
        velocity = ((angles - self.previous_angles) / self.dt if self.previous_angles is not None
                    else np.zeros_like(angles))
        self.previous_angles = angles
        self.mailbox.publish_state(angles, velocity)
        drivers = self.hands[:, 0]
        measured = np.clip(1. - (q[drivers] - self.lower[drivers]) / (self.upper[drivers] - self.lower[drivers]), 0., 1.)
        self.mailbox.publish_gripper_state(measured)
        return {arm: dict(joints_deg=angles[i].tolist(), gripper_position_rad=float(q[drivers[i]]))
                for i, arm in enumerate('AB')}


def run(args, app, camera_environment):
    import carb
    import omni.usd
    from pxr import PhysxSchema
    from isaacsim.core.api import World
    from isaacsim.core.experimental.prims import Articulation
    from .isaac_cameras import IsaacCameras
    from .isaac_preset import workcell_configuration
    from .isaac_scene import ARTICULATION, FIXED_CABINETS, RELEASE, IsaacSceneEditor, build_workcell

    settings = carb.settings.get_settings()
    settings.set_bool('/physics/updateToUsd', True)
    dt = 1. / args.physics_hz
    context = omni.usd.get_context()
    world = World(physics_dt=dt, rendering_dt=dt, stage_units_in_meters=1., backend='numpy', device='cpu')
    stage = context.get_stage()
    into_base = build_workcell(stage, args.usd, args.env_usd)
    # Bound the contact solve to the 20 ms control period on this workcell.
    iterations = PhysxSchema.PhysxArticulationAPI.Get(stage, ARTICULATION).GetSolverPositionIterationCountAttr()
    authored_iterations = iterations.Get()
    if authored_iterations is not None and authored_iterations > 128:
        iterations.Set(128)
    preset = cache(partial(workcell_configuration, scene_file=args.env_usd, into_base=into_base))
    mailbox = PhysicsMailbox()
    controller = VirtualMarvinController(mailbox, bind_ip=args.bind_ip, state_hz=args.state_hz,
                                         controller_version=args.controller_version, log_commands=not args.quiet)
    scene = SceneServer(args.scene_data_dir, bind=args.scene_bind, port=args.scene_api_port,
                        edit_guard=controller.scene_edit, initial_configuration=preset,
                        environment_object_ids=tuple(name.lower() for name in FIXED_CABINETS))
    editor = IsaacSceneEditor(stage, args.env_usd, into_base, preset(scene.state.assets))
    scene.start()
    cameras = None
    stop = threading.Event()
    previous = signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        editor.apply(scene.state.consume_configuration())
        if not args.no_camera_server:
            cameras = IsaacCameras(stage, robot_usd=args.usd, scene_usd=args.env_usd,
                                   environment=camera_environment, bind=args.camera_bind,
                                   port=args.camera_port, fps=args.camera_fps, scene_status=scene.state.snapshot).start()
        world.reset()
        drives = M6Drives(Articulation(ARTICULATION), mailbox, dt,
                          RELEASE / 'source/urdf/Marvin_M6_RAG100P_relpath.urdf')
        controller.start()
        LOG.info('Isaac M6 control, scene and camera services are on the Base network')
        start = clock = time.monotonic()
        while app.is_running() and not stop.is_set():
            if args.duration and time.monotonic() - start >= args.duration:
                break
            request = scene.state.consume_configuration()
            if request is not None:
                resetting = request.get('reset_robot') is True
                try:
                    with controller.scene_edit(resetting):
                        editor.apply(request)
                        if resetting:
                            drives.reset()
                            controller.reset_scene_commands(drives.observe)
                    scene.state.report_apply_error(None)
                except Exception as error:
                    scene.state.report_apply_error(error)
                    LOG.exception('Could not apply scene revision %s', request['config_revision'])
            drives.apply()
            world.step(render=False)
            arms = drives.publish()
            scene.state.publish_physics(dict(applied_revision=editor.revision))
            if cameras:
                cameras.capture(world, arms, editor)
            clock = max(clock + dt, time.monotonic() - .15)
            delay = clock - time.monotonic()
            if delay > 0:
                stop.wait(delay)
    finally:
        signal.signal(signal.SIGTERM, previous)
        controller.stop()
        scene.close()
        if cameras:
            cameras.close()
