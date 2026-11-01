"""Table 2: distances a_i between the joint axes, derived from the Table 1 coordinates.

Each a_i is the difference of two Table 1 coordinates in the direction the distance runs.
Output goes to the terminal and the CoppeliaSim console.

    python table2_distances.py
"""
from irb4600_api import IRB4600
from table1_joint_centers import measure_table1


def distances(t):
    """{'a1'..'a6': (description, formula, value [m])} from a Table 1 dict."""
    p = {k: v[0] for k, v in t.items()}
    return {
        'a1': ('J1 frame -> J2 axis (base height)', 'z(J2) - z(J1)', p['J2'][2] - p['J1'][2]),
        'a2': ('J1 axis -> J2 axis (shoulder offset)', 'x(J2) - x(J1)', p['J2'][0] - p['J1'][0]),
        'a3': ('J2 axis -> J3 axis (upper arm)', 'z(J3) - z(J2)', p['J3'][2] - p['J2'][2]),
        'a4': ('J3 axis -> J4 axis (elbow offset)', 'z(J4) - z(J3)', p['J4'][2] - p['J3'][2]),
        'a5': ('J3 axis -> wrist centre (forearm)', 'x(J5) - x(J3)', p['J5'][0] - p['J3'][0]),
        'a6': ('wrist centre -> q0 (flange offset)', 'x(q0) - x(J5)', p['q0'][0] - p['J5'][0]),
    }


if __name__ == '__main__':
    robot = IRB4600()
    t = measure_table1(robot)
    a = distances(t)
    robot.log('=== Table 2: distances a_i between joint axes (home position) ===')
    for k, (desc, formula, value) in a.items():
        robot.log(f'{k} = {formula:14s} = {value:.4f} m   {desc}')
    robot.log(f'check: a2 + a5 + a6 = {a["a2"][2] + a["a5"][2] + a["a6"][2]:.4f} m,'
              f' x(q0) = {t["q0"][0][0]:.4f} m')
    robot.log(f'check: a1 + a3 + a4 = {a["a1"][2] + a["a3"][2] + a["a4"][2]:.4f} m,'
              f' z(q0) = {t["q0"][0][2]:.4f} m')
