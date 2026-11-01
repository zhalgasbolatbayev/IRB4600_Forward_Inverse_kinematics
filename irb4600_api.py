"""Small helper API for the ABB IRB-4600 in CoppeliaSim (used by every script in this folder).

Requirements (once):  pip install coppeliasim-zmqremoteapi-client numpy
CoppeliaSim must be open; it starts the ZMQ remote API server on port 23000 by itself.

    from irb4600_api import IRB4600
    robot = IRB4600()              # connects, loads the robot model if the scene has none
    robot.set_joints_deg([0, -45, 0, 0, 0, 0])
    print(robot.pose_in_base(robot.connection))
"""
import math
import os

import numpy as np

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

MODEL_FILE = r'C:\Program Files\CoppeliaRobotics\CoppeliaSimPro\models\robots\non-mobile\ABB IRB 4600-40-255.ttm'


def H(m):
    """CoppeliaSim 12-number matrix -> 4x4 homogeneous matrix."""
    return np.vstack([np.array(m).reshape(3, 4), [0, 0, 0, 1]])


class IRB4600:
    def __init__(self, host='localhost', port=23000):
        self.sim = RemoteAPIClient(host, port).require('sim')
        self.robot = self.sim.getObject('/IRB4600', {'noError': True})
        if self.robot == -1:
            assert os.path.exists(MODEL_FILE), f'Robot model not found: {MODEL_FILE}'
            self.robot = self.sim.loadModel(MODEL_FILE)
            self.sim.setObjectPosition(self.robot, [0, 0, 0], self.sim.handle_world)
        # The 6 robot joints in order J1..J6 (skips auxJoint, which belongs to the model's IK script)
        self.joints = [h for h in self.sim.getObjectsInTree(self.robot, self.sim.sceneobject_joint)
                       if self.sim.getObjectAlias(h, 2).startswith('/IRB4600/joint')]
        self.connection = self.sim.getObject('/IRB4600/connection')  # hand-effector frame (q, u, v, w)

    # --- joints -------------------------------------------------------------------------------
    def get_joints_deg(self):
        return [math.degrees(self.sim.getJointPosition(j)) for j in self.joints]

    def set_joints_deg(self, q_deg):
        """Set all 6 joints [deg]. Use with the simulation stopped."""
        for j, q in zip(self.joints, q_deg):
            self.sim.setJointPosition(j, math.radians(q))

    def home(self):
        self.set_joints_deg([0] * 6)

    def joint_limits_deg(self, i):
        """(min, max) of joint i (1..6) in degrees, or None if the joint is cyclic."""
        cyclic, (lo, span) = self.sim.getJointInterval(self.joints[i - 1])
        return None if cyclic else (math.degrees(lo), math.degrees(lo + span))

    # --- poses --------------------------------------------------------------------------------
    def pose_in_base(self, handle):
        """4x4 pose of an object in the fixed robot frame (Joint 1 frame).

        Not sim.getObjectMatrix(handle, joint1): relative to a joint, CoppeliaSim includes the joint's
        own rotation, so that frame turns with J1. The joint's world matrix excludes it, so go via world.
        """
        base = H(self.sim.getObjectMatrix(self.joints[0], self.sim.handle_world))
        return np.linalg.inv(base) @ H(self.sim.getObjectMatrix(handle, self.sim.handle_world))

    def joint_origin_and_axis(self, i):
        """Origin and rotation axis (local z) of joint i (1..6) in the fixed robot frame."""
        m = self.pose_in_base(self.joints[i - 1])
        return m[:3, 3] + 0.0, m[:3, 2] + 0.0

    # --- output -------------------------------------------------------------------------------
    def log(self, text=''):
        """Print to the terminal and to the CoppeliaSim console."""
        print(text)
        self.sim.addLog(self.sim.verbosity_scriptinfos, text)
