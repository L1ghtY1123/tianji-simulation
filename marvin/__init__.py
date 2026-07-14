"""Marvin M6 (dual-arm) + Robotiq 2F-85 Isaac Sim workspace API.

Usage — marvin.env.launch() MUST run before any other isaacsim import:

    from marvin import env
    app = env.launch(headless=True)

    sim = env.MarvinEnv()          # opens assets/Marvin_M6_Robotiq_jason.usd
    from marvin.robot import MarvinM6
    robot = MarvinM6(sim)
    sim.reset()
    robot.initialize()

    robot.left_gripper.move_to(0.70)   # close (ramped, steps the sim)
    robot.left_gripper.open()
"""

from . import env, gripper, robot, utils  # noqa: F401
