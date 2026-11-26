# CoppeliaSim IRB-4600: ROBT 501-701 project

Forward and inverse kinematics of the ABB IRB-4600 (CoppeliaSim model *ABB IRB 4600-40-255*),
derived in closed form with the Successive Screw Displacements Method, and tested in CoppeliaSim with Python.

- **Part 1, forward kinematics:** joint angles θ₁..θ₆ → hand pose [u v w q].
- **Part 2, inverse kinematics:** hand pose [u v w q] → all joint sets that reach it (up to 8).

All poses are expressed in the **fixed Joint 1 frame** at the home position (x forward, y left, z up).

## Setup (once)

1. Install CoppeliaSim (Edu or Pro). This project used CoppeliaSim Pro 4.10.
2. Install Python 3 (this project used 3.14) and the libraries:
   ```
   python -m pip install -r requirements.txt
   ```

## Running a script

1. Open CoppeliaSim. It starts the ZMQ remote API server on port 23000 by itself.
2. Keep the simulation **stopped** when a script starts. If the scene has no robot yet, the first script loads it.
3. In this folder run, for example:
   ```
   python ik_test.py
   ```
   Results appear in the terminal and in the CoppeliaSim console (bottom of the window).
   The two demos (`fk_A_matrices_q.py`, `ik_test.py`) then wait for **Run** in CoppeliaSim; quit them with Ctrl+C.

## Files

### Code

| File | What it does | How to run |
|------|--------------|------------|
| `irb4600_api.py` | Helper API used by all scripts: connects to CoppeliaSim, loads the robot if missing, finds joints J1..J6 and the hand frame `connection`, reads/sets joint angles, measures poses in the fixed Joint 1 frame, prints to terminal and CoppeliaSim console. | imported by the other scripts |
| `show_frames.py` | Draws the frames of the robot without moving it (x red, y green, z blue; a joint's z is its rotation axis). | `python show_frames.py` joint frames · `hand` hand frame only · `all` both · `off` remove |
| `table1_joint_centers.py` | **Table 1**: position of each joint centre, its axis sᵢ and limits, and the home hand frame q₀, u₀, v₀, w₀. | `python table1_joint_centers.py` |
| `table2_distances.py` | **Table 2**: distances a₁..a₆ between the joint axes, each with its formula, plus two sum checks. | `python table2_distances.py` |
| `fk_A_matrices_q.py` | **Part 1 (FK)**: symbolic screw matrices A₁..A₆ and hand pose [u v w q], sanity checks, LaTeX output. Demo: type 6 joint angles in a CoppeliaSim dialog; the robot moves there and the console compares this FK with CoppeliaSim. | `python fk_A_matrices_q.py`, then Run |
| `ik_solver.py` | **Part 2 (IK)**: closed-form IK by the wrist centre method, `ik(pose)` returns all solutions; `within_limits()` checks the joint limits. Running it checks the derivation symbolically and FK → IK → FK on 5000 random poses (no CoppeliaSim needed). | `python ik_solver.py` |
| `ik_test.py` | **Part 2 demo**: type a hand pose u, v, w, q (12 numbers) in a CoppeliaSim dialog; the console lists all solutions as REACHABLE / NOT REACHABLE, you choose which ones the robot shows (numbers or `all`), and each is measured in CoppeliaSim → PASS / FAIL. | `python ik_test.py`, then Run |
| `requirements.txt` | Python libraries to install. | `python -m pip install -r requirements.txt` |

### Screenshots, videos and documents

| Folder | Contents |
|--------|----------|
| `joints_screenshot/` | Each joint moved, the home position and the frames. |
| `Joints_axes_schematic/` | 2D sketches of the distances aᵢ and the screw axes sᵢ, s₀ᵢ, screw tables, frames. |
| `FK_transitional_points/` | Part 1 FK test poses: screenshots, joint inputs (`positions_list.txt`) and video. |
| `IK_demonstration/testing_IK_referring_to_FK/` | Part 2 Tests 1–6 (the Part 1 poses in reverse, 8 solutions, joint limits, out of reach): inputs (`input_lists.txt`), screenshots and video. |
| `IK_demonstration/Easy_sanity_check_for_user/` | Readable targets (2 m forward, left and right): inputs and video. |
| `IK_demonstration/All_poses_demonstration/` | Targets with 8, 6, 4 and 2 reachable solutions: inputs and video. |
| `Presentation_and_report/` | Final report and presentation (PDF). |

## IK input format

`ik_test.py` asks for the hand pose as 12 numbers: **u, v, w** (unit vectors of the hand frame) and **q** (hand position in metres).
For example, the hand pointing down at 1.5 m forward and 0.5 m high:
```
1, 0, 0,  0, -1, 0,  0, 0, -1,  1.5, 0, 0.5
```

| The hand points | u, v, w |
|-----------------|---------|
| forward (+x) | `0, 0, -1,  0, 1, 0,  1, 0, 0` |
| left (+y) | `0, 0, -1,  -1, 0, 0,  0, 1, 0` |
| right (−y) | `0, 0, -1,  1, 0, 0,  0, -1, 0` |
| down (−z) | `1, 0, 0,  0, -1, 0,  0, 0, -1` |
| up (+z) | `1, 0, 0,  0, 1, 0,  0, 0, 1` |

## Using the code in your own scripts

```python
from irb4600_api import IRB4600
from ik_solver import ik, within_limits

robot = IRB4600()
robot.set_joints_deg([30, 20, -20, 45, 30, 60])   # J1..J6 in degrees
pose = robot.pose_in_base(robot.connection)       # 4x4 hand pose [u v w q] in the Joint 1 frame
for theta in ik(pose):                            # all IK solutions, degrees
    print(theta, within_limits(theta))
robot.home()                                      # all joints back to 0
```

## Results in short

- **FK** agrees with CoppeliaSim within about 0.04 mm in position (from rounding a₆ = 0.1349 m) and 0° in orientation.
- **IK** gives up to 8 solutions: 2 (θ₁) × 2 (θ₃, elbow) × 2 (θ₅, wrist flip). Fewer are found when a branch
  is out of reach (|D| > 1) or singular (θ₅ = 0); the joint limits of J2, J3 and J5 reduce the reachable ones.
- In all CoppeliaSim tests the Part 1 joint angles were recovered, and every reachable solution reached the target pose within about 0.04 mm.

## Notes

- **Fixed frame** = Joint 1 frame at home position. Measure poses with `pose_in_base()`, not
  `sim.getObjectMatrix(obj, joint1)`, because the latter turns with joint 1.
- CoppeliaSim may place a joint frame anywhere along its own axis (e.g. y of J2 and J3, x of J4 and J6).
  Only the axis line matters for the screw method, so the distances aᵢ are not affected.
- **Joint limits** (deg) are read from the CoppeliaSim model and match the ABB product specification (3HAC032885-001, p. 62):
  J1 ±180, J2 −90..150, J3 −180..75, J4 ±400, J5 −125..120, J6 ±400.
- `ik_test.py` treats θ₅ within 0.05° of 0 as a wrist singularity (only θ₄ + θ₆ is fixed, θ₄ = 0 is listed),
  and |D| within 10⁻⁶ of 1 as a straight arm (the two elbow solutions merge).
- The IK does not check collisions and does not choose one solution: all solutions are listed.
