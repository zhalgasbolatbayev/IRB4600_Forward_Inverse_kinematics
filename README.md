# CoppeliaSim IRB-4600: ROBT 501-701 project

Python scripts for the direct kinematics of the ABB IRB-4600 (CoppeliaSim model *ABB IRB 4600-40-255*),
using the Successive Screw Displacements Method.

## Setup (once)

1. Install CoppeliaSim (Edu or Pro).
2. Install Python 3 and the libraries:
   ```
   python -m pip install -r requirements.txt
   ```

## Running a script

1. Open CoppeliaSim. It starts the ZMQ remote API server on port 23000 by itself.
2. Keep the simulation **stopped**: the robot model has its own script that may move the joints during simulation.
3. In this folder run, for example:
   ```
   python table1_joint_centers.py
   ```
   If the scene has no robot yet, the first script you run loads it.
   Results appear in the terminal and in the CoppeliaSim console (bottom of the window).

## Files

| File | What it does | How to run |
|------|--------------|------------|
| `irb4600_api.py` | Helper API used by all scripts: connects to CoppeliaSim, loads the robot if missing, finds joints J1..J6 and the hand frame `connection`, reads/sets joint angles, measures poses in the fixed Joint 1 frame, prints to terminal and CoppeliaSim console. | imported by the other scripts |
| `show_frames.py` | Draws the frames of the robot without moving it (x red, y green, z blue; a joint's z is its rotation axis). | `python show_frames.py` joint frames · `hand` hand frame only · `all` both · `off` remove |
| `table1_joint_centers.py` | **Table 1**: position of each joint centre, its axis sᵢ and limits, and the home hand frame q₀, u₀, v₀, w₀, relative to the fixed Joint 1 frame. | `python table1_joint_centers.py` |
| `table2_distances.py` | **Table 2**: distances a₁..a₆ between the joint axes, each with its formula, plus two sum checks. | `python table2_distances.py` |
| `requirements.txt` | Python libraries to install. | `python -m pip install -r requirements.txt` |
| `joints_screenshot/` | Screenshots of each joint moved, the home position and the frames. | — |

## Using the API in your own code

```python
from irb4600_api import IRB4600

robot = IRB4600()
robot.set_joints_deg([0, -45, 0, 0, 0, 0])   # J1..J6 in degrees
print(robot.pose_in_base(robot.connection))  # 4x4 hand pose [u v w q] in the Joint 1 frame
robot.home()                                 # all joints back to 0
```

## Notes

- **Fixed frame** = Joint 1 frame at home position. Measure poses with `pose_in_base()`, not
  `sim.getObjectMatrix(obj, joint1)`, because the latter turns with joint 1.
- CoppeliaSim may place a joint frame anywhere along its own axis (e.g. y of J2 and J3, x of J4 and J6).
  Only the axis line matters for the screw method, so the distances aᵢ are not affected.
