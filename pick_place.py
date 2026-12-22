"""
Stage 2: full pick-and-place demo.

The Kuka IIWA arm picks each of the three colored blocks in turn and stacks
them in a target zone on the table. Prints per-block success/failure based
on how close the block ends up to its target position.

Run:
    python pick_place.py

Expected: PyBullet GUI opens, arm picks each block one at a time and stacks
them, prints a results summary, keeps the window open until you close it.
"""

from __future__ import annotations
import time

import numpy as np
import pybullet as p

from scene import build_scene, TABLE_TOP_Z, BLOCK_HALF
from controller import move_to_pose, grab, release


# Target zone on the table where blocks are stacked
TARGET_BASE = np.array([0.55, -0.20, TABLE_TOP_Z + BLOCK_HALF])

# Motion profile parameters
HOVER_Z_OFFSET = 0.15        # how high above the block the arm hovers before descending
GRASP_Z_OFFSET = 0.03        # how close to the block the end effector gets before grabbing
LIFT_Z_EXTRA = 0.05          # extra lift after grasping so the block clears any obstacles
SUCCESS_RADIUS = 0.08        # x-y distance from target that counts as success


def pick_and_place_block(
    robot_id: int,
    block_id: int,
    target_pos: np.ndarray,
    label: str = "",
    gui: bool = True,
) -> bool:
    """Run the full pick-and-place cycle for one block. Return True on success."""
    sleep = 1.0 / 240.0 if gui else 0.0

    # Where is the block right now
    block_pos, _ = p.getBasePositionAndOrientation(block_id)
    block_pos = np.array(block_pos)

    # 1. Hover above the block
    hover_block = block_pos.copy()
    hover_block[2] += HOVER_Z_OFFSET
    print(f"  {label}: hover above block at {hover_block.round(3)}")
    move_to_pose(robot_id, hover_block, steps=100, gui=gui, sleep=sleep)

    # 2. Descend to grasp pose
    grasp_pos = block_pos.copy()
    grasp_pos[2] += GRASP_Z_OFFSET
    print(f"  {label}: descend to grasp")
    move_to_pose(robot_id, grasp_pos, steps=80, gui=gui, sleep=sleep)

    # 3. Attach the block
    print(f"  {label}: grab")
    constraint_id = grab(robot_id, block_id)

    # 4. Lift
    lift_pos = grasp_pos.copy()
    lift_pos[2] += HOVER_Z_OFFSET + LIFT_Z_EXTRA
    print(f"  {label}: lift")
    move_to_pose(robot_id, lift_pos, steps=80, gui=gui, sleep=sleep)

    # 5. Move to above the target
    hover_target = target_pos.copy()
    hover_target[2] += HOVER_Z_OFFSET
    print(f"  {label}: move to target at {hover_target.round(3)}")
    move_to_pose(robot_id, hover_target, steps=120, gui=gui, sleep=sleep)

    # 6. Descend to drop
    drop_pos = target_pos.copy()
    drop_pos[2] += GRASP_Z_OFFSET
    print(f"  {label}: descend to drop")
    move_to_pose(robot_id, drop_pos, steps=80, gui=gui, sleep=sleep)

    # 7. Release
    print(f"  {label}: release")
    release(constraint_id)

    # 8. Retract
    retract_pos = drop_pos.copy()
    retract_pos[2] += HOVER_Z_OFFSET + LIFT_Z_EXTRA
    print(f"  {label}: retract")
    move_to_pose(robot_id, retract_pos, steps=60, gui=gui, sleep=sleep)

    # Let the released block settle
    for _ in range(80):
        p.stepSimulation()
        if gui:
            time.sleep(sleep)

    # Measure success: final block position close to target in x-y
    final_pos, _ = p.getBasePositionAndOrientation(block_id)
    final_pos = np.array(final_pos)
    distance = float(np.linalg.norm(final_pos[:2] - target_pos[:2]))
    success = distance < SUCCESS_RADIUS
    print(f"  {label}: final distance {distance:.3f} m, success={success}")
    return success


def main(gui: bool = True) -> None:
    scene = build_scene(gui=gui)
    robot_id = scene["robot"]
    blocks = scene["blocks"]

    # Let the initial scene settle before the first motion
    for _ in range(100):
        p.stepSimulation()
        if gui:
            time.sleep(1.0 / 240.0)

    results = []
    for i, (color, block_id) in enumerate(blocks):
        # Stack blocks on top of each other at the target zone
        target = TARGET_BASE.copy()
        target[2] += i * (2 * BLOCK_HALF)
        print(f"\n=== Block {i + 1}/{len(blocks)}: {color} ===")
        success = pick_and_place_block(
            robot_id, block_id, target, label=color, gui=gui
        )
        results.append((color, success))

    print("\n=== Results ===")
    for color, success in results:
        print(f"  {color}: {'SUCCESS' if success else 'FAIL'}")
    total_success = sum(1 for _, s in results if s)
    print(f"  {total_success}/{len(results)} successful")

    if gui:
        print("\nDone. Close the GUI window to exit.")
        try:
            while p.isConnected():
                p.stepSimulation()
                time.sleep(1.0 / 240.0)
        except KeyboardInterrupt:
            pass
        finally:
            if p.isConnected():
                p.disconnect()
    else:
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    main(gui=True)
