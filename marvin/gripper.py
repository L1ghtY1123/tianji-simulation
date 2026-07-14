"""Robotiq 2F-85 gripper API (one per arm of the Marvin M6).

Both grippers live inside the robot's single 26-DOF articulation. PhysX
deduplicates the merged joint names: the left gripper (first in enumeration)
keeps plain names (`finger_joint`), the right one gets a `_0` suffix
(`finger_joint_0`) — the same convention the tianji runner uses. Only the
master `finger_joint` is driven; the five followers are PhysX mimic joints.
"""

MASTER_JOINT = "finger_joint"
FOLLOWER_JOINTS = [
    "right_outer_knuckle_joint",
    "left_inner_finger_joint",
    "right_inner_finger_joint",
    "left_inner_finger_knuckle_joint",
    "right_inner_finger_knuckle_joint",
]
OPEN = 0.0          # rad
CLOSE = 0.70        # rad; USD joint limit is 47 deg (~0.82 rad)
SIDE_SUFFIX = {"left": "", "right": "_0"}


class RobotiqGripper:
    """Thin wrapper over one gripper's DOFs inside a MarvinM6 articulation."""

    def __init__(self, robot, side):
        if side not in SIDE_SUFFIX:
            raise ValueError(f"side must be 'left' or 'right', got {side!r}")
        self.robot = robot
        self.side = side
        suffix = SIDE_SUFFIX[side]
        self.master = MASTER_JOINT + suffix
        self.followers = [f + suffix for f in FOLLOWER_JOINTS]
        self.root_path = f"{robot.prim_path}/gripper_{side}/Robotiq_2F_85"
        self.base_path = f"{self.root_path}/base_link"
        self.knuckle_path = f"{self.root_path}/left_outer_knuckle"
        self.grasp_frame_path = f"{self.base_path}/grip_frame"
        self.flange_path = f"{robot.prim_path}/Link7_{'L' if side == 'left' else 'R'}"

    # -- commands -------------------------------------------------------------
    def set_target(self, rad):
        """Set the drive target instantly (no stepping)."""
        self.robot.set_joint_target(self.master, rad)

    def move_to(self, rad, seconds=1.4, hold_steps=60, render=False):
        """Ramp the drive target to `rad`, stepping the sim. Returns final position."""
        self.robot.ramp_joints([self.master], rad, seconds=seconds,
                               hold_steps=hold_steps, render=render)
        return self.position

    def close(self, rad=CLOSE, **kwargs):
        return self.move_to(rad, **kwargs)

    def open(self, rad=OPEN, **kwargs):
        return self.move_to(rad, **kwargs)

    # -- state ---------------------------------------------------------------
    @property
    def position(self):
        """Master finger_joint position in radians."""
        return self.robot.get_joint_position(self.master)

    def follower_positions(self):
        return {name: self.robot.get_joint_position(name) for name in self.followers}

    def is_grasping(self, close_target=CLOSE, tol=0.05):
        """True if the fingers stalled short of the close target (object in grip).
        Only meaningful while a close command at `close_target` is being held."""
        return self.position < close_target - tol

    def grasp_frame_world_pos(self):
        """World position of the asset's grasp frame (between the fingertips)."""
        return self.robot.env.prim_world_pos(self.grasp_frame_path)
