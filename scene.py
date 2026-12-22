"""
Stage 1: build a PyBullet scene with a table, a Kuka IIWA arm, and three
colored blocks. Opens a GUI window.

Run:
    python scene.py

Expected: a window opens, you see a Kuka arm on a table with three colored
blocks (red, green, blue) in front of it. Rotate with mouse drag. Close the
window to exit.
"""

from __future__ import annotations
import time
from typing import Dict, List, Tuple

try:
    import pybullet as p
    import pybullet_data
except ImportError as exc:
    raise SystemExit(
        "PyBullet is not installed. Install with: pip install pybullet"
    ) from exc


# Where the Kuka base sits on top of the table
ROBOT_BASE_Z = 0.625
# Where the table top is (matches table.urdf default)
TABLE_TOP_Z = 0.625
# Block half-size (so a block is 6 cm on a side)
BLOCK_HALF = 0.03


def build_scene(gui: bool = True) -> Dict:
    """Create the simulation world. Returns the handles for each object."""
    client = p.connect(p.GUI if gui else p.DIRECT)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    p.setGravity(0, 0, -9.81)

    plane_id = p.loadURDF("plane.urdf")

    table_id = p.loadURDF(
        "table/table.urdf",
        basePosition=[0.5, 0, -0.05],
        useFixedBase=True,
    )

    robot_id = p.loadURDF(
        "kuka_iiwa/model.urdf",
        basePosition=[0, 0, ROBOT_BASE_Z],
        useFixedBase=True,
    )

    # Three colored blocks arranged in front of the arm
    block_specs: List[Tuple[str, List[float], List[float]]] = [
        ("red",   [1.0, 0.0, 0.0, 1.0], [0.55,  0.10, TABLE_TOP_Z + BLOCK_HALF]),
        ("green", [0.0, 1.0, 0.0, 1.0], [0.55,  0.00, TABLE_TOP_Z + BLOCK_HALF]),
        ("blue",  [0.0, 0.0, 1.0, 1.0], [0.55, -0.10, TABLE_TOP_Z + BLOCK_HALF]),
    ]

    block_ids: List[Tuple[str, int]] = []
    for name, color, pos in block_specs:
        col_id = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[BLOCK_HALF, BLOCK_HALF, BLOCK_HALF],
        )
        vis_id = p.createVisualShape(
            p.GEOM_BOX,
            halfExtents=[BLOCK_HALF, BLOCK_HALF, BLOCK_HALF],
            rgbaColor=color,
        )
        body_id = p.createMultiBody(
            baseMass=0.05,
            baseCollisionShapeIndex=col_id,
            baseVisualShapeIndex=vis_id,
            basePosition=pos,
        )
        block_ids.append((name, body_id))

    # Position the default camera so the whole scene is visible on first run
    p.resetDebugVisualizerCamera(
        cameraDistance=1.6,
        cameraYaw=50,
        cameraPitch=-30,
        cameraTargetPosition=[0.5, 0, 0.6],
    )

    return {
        "client": client,
        "plane": plane_id,
        "table": table_id,
        "robot": robot_id,
        "blocks": block_ids,
    }


def run_until_user_closes() -> None:
    build_scene(gui=True)
    print("Scene ready. Rotate with mouse. Close the window or press Ctrl+C to exit.")
    try:
        while p.isConnected():
            p.stepSimulation()
            time.sleep(1.0 / 240.0)
    except KeyboardInterrupt:
        print("Interrupted by user.")
    finally:
        if p.isConnected():
            p.disconnect()


if __name__ == "__main__":
    run_until_user_closes()
