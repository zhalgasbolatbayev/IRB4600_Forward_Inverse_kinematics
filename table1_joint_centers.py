"""Table 1: position of each joint centre and its axis, relative to the fixed Joint 1 frame (home position).

Reads the values from CoppeliaSim. The robot is put at home for the measurement and returned to its
previous pose afterwards. Output goes to the terminal and the CoppeliaSim console.

    python table1_joint_centers.py

Note: CoppeliaSim may place a joint frame anywhere along its own axis (e.g. y of J2, J3; x of J4, J6).
Only the axis line matters for the screw method.
"""
from irb4600_api import IRB4600


def measure_table1(robot):
    """{'J1'..'J6': (origin, axis), 'q0': (origin, u0, v0, w0)} at home position, fixed Joint 1 frame."""
    q_saved = robot.get_joints_deg()
    robot.home()
    try:
        table = {f'J{i}': robot.joint_origin_and_axis(i) for i in range(1, 7)}
        m = robot.pose_in_base(robot.connection)
        table['q0'] = (m[:3, 3] + 0.0, m[:3, 0] + 0.0, m[:3, 1] + 0.0, m[:3, 2] + 0.0)
    finally:
        robot.set_joints_deg(q_saved)
    return table


def fmt(v):
    return '(' + ', '.join(f'{x:7.4f}' for x in v) + ')'


if __name__ == '__main__':
    robot = IRB4600()
    t = measure_table1(robot)
    robot.log('=== Table 1: joint centres at home position (fixed Joint 1 frame) ===')
    robot.log(f'{"joint":6s} {"x [m]":>8s} {"y [m]":>8s} {"z [m]":>8s}   {"axis s_i":24s} limits [deg]')
    for i in range(1, 7):
        p, s = t[f'J{i}']
        lim = robot.joint_limits_deg(i)
        lim = 'cyclic' if lim is None else f'{lim[0]:.0f} .. {lim[1]:.0f}'
        robot.log(f'J{i:<5d} {p[0]:8.4f} {p[1]:8.4f} {p[2]:8.4f}   {fmt(s):24s} {lim}')
    q0, u0, v0, w0 = t['q0']
    robot.log(f'q0     {q0[0]:8.4f} {q0[1]:8.4f} {q0[2]:8.4f}   hand frame: u0 {fmt(u0)}  v0 {fmt(v0)}  w0 {fmt(w0)}')
