"""Marvin M6 dual-arm robot API.

The USD composes to a single PhysX articulation rooted at
/Marvin_M6_Robotiq/root_joint: 14 arm DOFs (Joint1..7_L/R) plus 6 DOFs per
Robotiq gripper (see marvin.gripper for the naming convention).
"""

import numpy as np

from .gripper import RobotiqGripper

PRIM_PATH = "/Marvin_M6_Robotiq"
ARM_JOINTS = [f"Joint{i}_{s}" for s in ("L", "R") for i in range(1, 8)]
EXPECTED_NUM_DOF = 26


class MarvinM6:
    def __init__(self, env, prim_path=PRIM_PATH):
        self.env = env
        self.prim_path = prim_path
        self.articulation = None
        self.dof_names = []
        self.left_gripper = RobotiqGripper(self, "left")
        self.right_gripper = RobotiqGripper(self, "right")
        self._rigid_prims = {}

    # -- lifecycle -------------------------------------------------------------
    def initialize(self):
        """Bind to the physics articulation. Call after env.reset() (and again
        after any later reset — physics views are rebuilt on reset)."""
        from isaacsim.core.prims import SingleArticulation

        last_exc = None
        for path in (f"{self.prim_path}/root_joint", self.prim_path):
            try:
                art = SingleArticulation(path, name="marvin_m6")
                art.initialize(self.env.sim_view)
                if art.num_dof:
                    self.articulation = art
                    break
            except Exception as exc:
                last_exc = exc
        if self.articulation is None:
            raise RuntimeError(f"articulation init failed under {self.prim_path}: {last_exc}")
        self.dof_names = list(self.articulation.dof_names)
        self._rigid_prims = {}
        if self.articulation.num_dof != EXPECTED_NUM_DOF:
            print(f"[marvin.robot] WARNING: expected {EXPECTED_NUM_DOF} DOFs, "
                  f"got {self.articulation.num_dof}: {self.dof_names}")
        return self

    # -- joints ----------------------------------------------------------------
    def dof_index(self, name):
        return self.articulation.get_dof_index(name)

    def get_joint_position(self, name):
        return float(self.articulation.get_joint_positions()[self.dof_index(name)])

    def get_joint_positions(self):
        return {n: float(p) for n, p in zip(self.dof_names, self.articulation.get_joint_positions())}

    def set_joint_target(self, name, rad):
        """Set one DOF's position drive target (no stepping)."""
        self.set_joint_targets({name: rad})

    def set_joint_targets(self, targets):
        """Set several DOF drive targets at once. targets: {dof_name: rad}."""
        from isaacsim.core.utils.types import ArticulationAction

        idxs = np.array([self.dof_index(n) for n in targets])
        vals = np.array(list(targets.values()), dtype=float)
        self.articulation.apply_action(ArticulationAction(joint_positions=vals, joint_indices=idxs))

    def ramp_joints(self, names, target_rad, seconds=1.4, hold_steps=60, render=False):
        """Ramp several DOFs' drive targets to the same value while stepping the
        sim, then hold. All DOFs start the ramp from the first one's position."""
        dt = self.env.physics_dt
        current = self.get_joint_position(names[0])
        rate = abs(target_rad - current) / max(seconds, dt)
        tgt = current
        for _ in range(int(seconds / dt) + hold_steps):
            tgt = min(tgt + rate * dt, target_rad) if target_rad >= tgt else max(tgt - rate * dt, target_rad)
            self.set_joint_targets({n: tgt for n in names})
            self.env.step(render=render)
        return {n: self.get_joint_position(n) for n in names}

    def ramp_joint(self, name, target_rad, **kwargs):
        return self.ramp_joints([name], target_rad, **kwargs)[name]

    # -- bodies ----------------------------------------------------------------
    def rigid(self, prim_path):
        """Cached SingleRigidPrim view for a link (world poses via tensor API)."""
        if prim_path not in self._rigid_prims:
            from isaacsim.core.prims import SingleRigidPrim
            rp = SingleRigidPrim(prim_path, name=prim_path.rsplit("/", 1)[-1] + "_view")
            rp.initialize(self.env.sim_view)
            self._rigid_prims[prim_path] = rp
        return self._rigid_prims[prim_path]

    def body_world_pose(self, prim_path):
        """(position, quat_wxyz) of a rigid link, live from physics."""
        return self.rigid(prim_path).get_world_pose()
