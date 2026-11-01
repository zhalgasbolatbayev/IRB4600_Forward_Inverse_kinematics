"""Make the frames of the IRB-4600 visible in CoppeliaSim (the robot is not moved).

x red, y green, z blue. A joint's z axis is its rotation (screw) axis.
The lines are drawn where the frames are now; run again after moving the robot.

    python show_frames.py        -> the 6 joint frames (replaces earlier drawings)
    python show_frames.py hand   -> only the hand-effector frame (connection)
    python show_frames.py all    -> joint frames and hand frame
    python show_frames.py off    -> remove
"""
import json
import sys

import numpy as np

from irb4600_api import IRB4600, H

LENGTH = 0.3   # axis length [m]
SIGNAL = 'robt501_frame_drawings'  # remembers the drawing handles so they can be removed later

robot = IRB4600()
sim = robot.sim

# Remove the previous drawings
old = sim.getStringSignal(SIGNAL)
if old:
    for h in json.loads(old):
        sim.removeDrawingObject(h)
    sim.clearStringSignal(SIGNAL)

mode = sys.argv[1] if len(sys.argv) > 1 else 'joints'
if mode == 'off':
    robot.log('Frames removed')
    sys.exit()

frames = [(f'joint{i}', j, 4) for i, j in enumerate(robot.joints, 1)] if mode in ('joints', 'all') else []
if mode in ('hand', 'all'):
    frames.append(('connection', robot.connection, 7))

robot.log(f'=== Frames shown: {mode} ===')
handles = []
for name, obj, width in frames:
    m = H(sim.getObjectMatrix(obj, sim.handle_world))
    origin = m[:3, 3]
    for col, rgb in zip(range(3), ([1, 0, 0], [0, 0.8, 0], [0, 0, 1])):
        h = sim.addDrawingObject(sim.drawing_lines | sim.drawing_overlay, width, 0, -1, 1, rgb)
        sim.addDrawingObjectItem(h, origin.tolist() + (origin + LENGTH * m[:3, col]).tolist())
        handles.append(h)
    robot.log(f'{name:10s} z axis (world) {np.round(m[:3, 2], 3) + 0.0}')

sim.setStringSignal(SIGNAL, json.dumps(handles))
robot.log('Frames drawn (x red, y green, z blue)')
