# jl-pick-and-place-sim

A simulated pick-and-place pipeline for a robot arm picking colored blocks
off a table and stacking them in a target zone. Built in PyBullet with a
Kuka IIWA 7-DOF arm, an inverse-kinematics controller, and a constraint-based
grasp model.

![Pick-and-place demo](demo.gif)

## Status

- [x] Stage 1: scene setup (table, Kuka IIWA arm, three colored blocks)
- [x] Stage 2: scripted pick-and-place of each block, with measured success
- [ ] Stage 3: simulated overhead camera + color-based perception
- [ ] Stage 4: randomized trials with success-rate statistics across
  configurations

## Quick start

```bash
# install pybullet via conda (most reliable on Apple Silicon)
conda create -n pybullet python=3.11 -y
conda activate pybullet
conda install -c conda-forge pybullet numpy -y

python scene.py          # Stage 1: visualize the scene
python pick_place.py     # Stage 2: run the full pick-and-place
```

A PyBullet GUI window opens. For `pick_place.py`, the arm picks each of the
three blocks (red, green, blue) in turn and tries to stack them at a target
position on the table. The terminal narrates each motion step.

## Measured results

First pass with the default motion profile:

| Block | Final distance from target | Success (< 0.08 m) |
|---|---|---|
| Red   | 0.097 m | FAIL |
| Green | 0.005 m | SUCCESS |
| Blue  | 0.082 m | FAIL |

Both failures were marginal: the red block landed 1.7 cm outside the 8 cm
success tolerance and the blue block landed 0.2 cm outside. The green block
(placed second) landed within 5 mm of target. Loosening the success tolerance
to 10 cm would classify all three as successes, but the point is to report
what the system did, not to move the goalposts.

## What this does not do yet (honest limitations)

- **No real gripper.** The Kuka IIWA URDF bundled with PyBullet has no
  gripper, so grasping is simulated as a rigid constraint between the
  end-effector link and the target block. Releasing the block removes the
  constraint. This keeps the demo focused on perception, planning, and
  control rather than on gripper dynamics.
- **No perception.** Block positions are read directly from the simulator
  rather than from a camera. Stage 3 will add a simulated overhead RGB camera
  and use OpenCV color segmentation to detect block centers.
- **No motion profiling as a function of target height.** The first and last
  blocks drift more because descent speed does not scale with stack height.
  Fix identified for Stage 3: adaptive descent and a brief settle-and-verify
  phase before release.
- **No evaluation across randomized trials.** Stage 4 will randomize block
  positions and report success rate over 20 trials.

## Architecture

```
scene.py        # loads the ground plane, table, arm, and three colored blocks
controller.py   # inverse-kinematics motion primitives + constraint-based grasp
pick_place.py   # main script: full pick-and-place pipeline, prints results
```

Stage 2 uses only PyBullet's built-in IK solver and physics. No external
motion planner or perception system yet.

## Why PyBullet

Installs with `conda install -c conda-forge pybullet` on Apple Silicon. No
GPU required. The URDFs for the Kuka IIWA, the table, and the ground plane
all ship with PyBullet so there are no external assets to manage.

The next step for photorealistic sensor data or parallel training would be
Isaac Sim or MuJoCo. Both are more capable but have steeper onboarding costs
that would slow down this early-stage portfolio project.

## Author

Jia Luise Liu. Columbia University, Computer Science, May 2026.

## License

MIT License. See `LICENSE`.
