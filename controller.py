"""
Stage 2: scripted pick-and-place controller for the Kuka IIWA arm.
Uses PyBullet's inverse kinematics and a constraint-based grasp.

Why constraint-based grasp: the Kuka IIWA URDF bundled with PyBullet does
not include a gripper, so we simulate a grasp by creating a rigid constraint
between the end-effector link and the target block. Releasing the block
removes the constraint. This is a common demo pattern that keeps the focus
on perception, planning, and control rather than on gripper dynamics.
"""

from __future__ import annotations
import time
from typing import Tuple

import numpy as np
import pybullet as p

# Kuka IIWA end-effector link index (link 6 for the 7-joint model)
EE_LINK_INDEX = 6

# Default downward-pointing end-effector orientation
# (roll pi, pitch 0, yaw 0 makes the tool axis point in -z)
DOWNWARD_ORIENTATION = p.getQuaternionFromEuler([np.pi, 0.0, 0.0])

# Default control settings
DEFAULT_MAX_FORCE = 200.0
DEFAULT_IK_MAX_ITERS = 200
DEFAULT_IK_RESIDUAL = 1e-5


def get_ee_state(robot_id: int) -> Tuple[np.ndarray, np.ndarray]:
    """Return the current end-effector world position and orientation quaternion."""
    link_state = p.getLinkState(robot_id, EE_LINK_INDEX)
    pos = np.array(link_state[0])
    orn = np.array(link_state[1])
    return pos, orn


def move_to_pose(
    robot_id: int,
    target_pos: np.ndarray,
    target_orn=None,
    steps: int = 120,
    sleep: float = 1.0 / 240.0,
    gui: bool = True,
    max_force: float = DEFAULT_MAX_FORCE,
) -> None:
    """
    Move the end effector to a target position by computing IK, issuing joint
    position commands, and stepping the simulation.

    target_pos: (3,) world coordinates.
    target_orn: optional quaternion. Defaults to downward (top-down grasp).
    steps: how many physics steps to run during the motion.
    sleep: seconds to sleep between steps (set 0 for headless speed).
    gui: when True, sleep between steps so the motion is visible.
    """
    if target_orn is None:
        target_orn = DOWNWARD_ORIENTATION

    target_pos_list = list(target_pos)
    target_orn_list = list(target_orn)

    joint_targets = p.calculateInverseKinematics(
        robot_id,
        EE_LINK_INDEX,
        target_pos_list,
        target_orn_list,
        maxNumIterations=DEFAULT_IK_MAX_ITERS,
        residualThreshold=DEFAULT_IK_RESIDUAL,
    )

    for joint_index, target_angle in enumerate(joint_targets):
        p.setJointMotorControl2(
            bodyUniqueId=robot_id,
            jointIndex=joint_index,
            controlMode=p.POSITION_CONTROL,
            targetPosition=target_angle,
            force=max_force,
        )

    for _ in range(steps):
        p.stepSimulation()
        if gui and sleep > 0:
            time.sleep(sleep)


def grab(robot_id: int, block_id: int) -> int:
    """
    Attach a block to the end effector with a fixed constraint.
    Returns the constraint id (pass to release() to let go).
    """
    ee_pos, ee_orn = get_ee_state(robot_id)
    block_pos, block_orn = p.getBasePositionAndOrientation(block_id)

    # Compute the block pose in the end-effector's local frame
    inv_ee_pos, inv_ee_orn = p.invertTransform(ee_pos, ee_orn)
    rel_pos, rel_orn = p.multiplyTransforms(
        inv_ee_pos, inv_ee_orn, block_pos, block_orn
    )

    constraint_id = p.createConstraint(
        parentBodyUniqueId=robot_id,
        parentLinkIndex=EE_LINK_INDEX,
        childBodyUniqueId=block_id,
        childLinkIndex=-1,
        jointType=p.JOINT_FIXED,
        jointAxis=[0, 0, 0],
        parentFramePosition=list(rel_pos),
        childFramePosition=[0, 0, 0],
        parentFrameOrientation=list(rel_orn),
    )
    return constraint_id


def release(constraint_id: int) -> None:
    """Remove a grasp constraint, releasing the attached block."""
    p.removeConstraint(constraint_id)
