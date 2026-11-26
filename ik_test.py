"""Inverse kinematics test of the IRB-4600 in CoppeliaSim (Part 1 poses in reverse).

1. Press Run in CoppeliaSim and type the final hand pose in the dialog: 12 numbers u, v, w, q
   (u, v, w = directions of the hand axes, q = position of the hand [m], all in the fixed Joint 1 frame).
2. ik() calculates all joint sets that reach this pose. The console lists them as REACHABLE or
   NOT REACHABLE (outside the joint limits).
3. A dialog asks which of the listed solutions to show (numbers or all). The robot moves to them, and its hand
   pose measured in CoppeliaSim is compared with the typed pose (the green dot marks the typed point).
4. Desired result (if / else): PASS if every shown solution reaches the typed pose and, for the poses of TESTS,
   the known joints are among the solutions, otherwise FAIL with the reason.
Yes/No dialogs then ask whether to show another solution and whether to test another pose.

Requires CoppeliaSim open with the simulation stopped.

    python ik_test.py        (then press Run in CoppeliaSim; Ctrl+C here to quit)
"""
import math
import time

import numpy as np

from ik_solver import fk, ik, within_limits
from irb4600_api import IRB4600

robot = IRB4600()
sim = robot.sim
TITLE = 'IRB-4600 inverse kinematics'
PROMPT = 'Enter the hand pose u, v, w, q (12 numbers separated by commas, q in metres):'
FIRST = '0, 0, -1,  -1, 0, 0,  0, 1, 0,  0, 1.5799, 1.6055'  # Test 1
SPEED = 45.0                        # joint speed of the demo motion [deg/s]
PAUSE = 1.0                         # stop at every solution [s]
DOT_SIGNAL = 'robt501_ik_dot'       # remembers the green dot handle, so a later run can remove a leftover

# Desired result
MAX_POSITION_MM = 0.1               # a_6 of Table 2 is rounded, which gives about 0.04 mm
MAX_ANGLE_DEG = 0.05                # joint angles and orientation
WRIST_TOL = math.sin(math.radians(MAX_ANGLE_DEG))  # theta5 closer to 0 than this counts as singular
ELBOW_TOL = 1e-6                    # |D| closer to 1 than this counts as a straight arm (one elbow)

# Known joints [deg] of the test poses. Only used at the end to judge the result, ik() never sees them.
TESTS = {
    'Test 1 (Part 1, Position 1)': [90, 0, 0, 0, 0, 0],
    'Test 2 (Part 1, Position 2)': [0, 90, -90, 0, 0, 0],
    'Test 3 (Part 1, Position 3)': [-60, 45, -30, 120, -70, 15],
    'Test 4 (8 solutions)': [30, 20, -20, 45, 30, 60],
    'Test 5 (joint limits)': [20, -30, 40, 50, -60, 70],
}


def clear_dot():
    """Remove the green dot, also one that a previous run left behind."""
    handle = sim.getInt32Signal(DOT_SIGNAL)
    if handle is not None:
        try:
            sim.removeDrawingObject(handle)
        except Exception:
            pass  # already gone
        sim.clearInt32Signal(DOT_SIGNAL)


def draw_dot(q):
    """Green dot at the point q of the fixed Joint 1 frame."""
    clear_dot()
    base = np.array(sim.getObjectMatrix(robot.joints[0], sim.handle_world)).reshape(3, 4)
    dot = sim.addDrawingObject(sim.drawing_spherepts, 0.04, 0, -1, 1, [0, 1, 0])
    sim.addDrawingObjectItem(dot, (base[:, :3] @ q + base[:, 3]).tolist())
    sim.setInt32Signal(DOT_SIGNAL, dot)


def wait(seconds):
    """Returns False if the simulation is stopped while waiting."""
    end = time.time() + seconds
    while time.time() < end:
        if sim.getSimulationState() == sim.simulation_stopped:
            return False
        time.sleep(0.05)
    return True


def move_smoothly(target):
    """Move all joints together from their current angles to `target` [deg], smooth start and stop.
    Returns False if the simulation is stopped during the motion."""
    start = robot.get_joints_deg()
    duration = max(1.0, max(abs(t - s) for s, t in zip(start, target)) / SPEED)
    t0 = time.time()
    while True:
        k = min(1.0, (time.time() - t0) / duration)
        k = (1 - math.cos(math.pi * k)) / 2  # 0 -> 1 with zero speed at both ends
        if sim.getSimulationState() == sim.simulation_stopped:
            return False
        robot.set_joints_deg([s + k * (t - s) for s, t in zip(start, target)])
        if k >= 1:
            return True
        time.sleep(0.02)


def read_pose(text):
    """Dialog text -> 4x4 hand pose [u v w q; 0 0 0 1], or None (with the reason in the console) if not valid."""
    try:
        values = [float(v) for v in text.replace(';', ',').split(',') if v.strip()]
    except ValueError:
        values = [math.nan]
    if not all(math.isfinite(v) for v in values):
        robot.log(f'Could not read "{text}". Use numbers separated by commas, e.g. {FIRST}')
        return None
    if len(values) != 12:
        robot.log(f'Need 12 numbers (u, v, w, q), got {len(values)}.')
        return None
    u, v, w, q = np.array(values).reshape(4, 3)
    M = np.column_stack([u, v, w])
    if np.abs(M.T @ M - np.eye(3)).max() > 0.01 or np.linalg.det(M) < 0:
        robot.log('u, v, w must be unit vectors at 90 deg to each other, with u = v x w. Try again.')
        return None
    # The typed u, v, w are rounded: use the closest exact rotation matrix
    U, _, Vt = np.linalg.svd(M)
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = U @ Vt, q
    return pose


def same_angle(a, b):
    """Same angle in degrees, full turns ignored."""
    return abs((a - b + 180) % 360 - 180) <= MAX_ANGLE_DEG


def is_singular(theta):
    """Wrist singularity theta5 = 0: J4 and J6 on one line, only theta4 + theta6 is fixed."""
    return abs(math.sin(math.radians(theta[4]))) < WRIST_TOL


def same_joints(theta, known):
    """True if a solution equals the known joints (theta4 + theta6 instead of both in a wrist singularity)."""
    if is_singular(known):
        return (all(same_angle(theta[i], known[i]) for i in (0, 1, 2, 4))
                and same_angle(theta[3] + theta[5], known[3] + known[5]))
    return all(same_angle(a, b) for a, b in zip(theta, known))


def pose_error(pose, target):
    """Position error [mm] and orientation error [deg] between two hand poses."""
    mm = 1000 * np.linalg.norm(pose[:3, 3] - target[:3, 3])
    # chord of the rotation: exact also for very small angles, where acos(trace) loses digits
    chord = np.linalg.norm(pose[:3, :3] - target[:3, :3]) / math.sqrt(8)
    return mm, math.degrees(2 * math.asin(min(1.0, chord)))


def known_test(pose):
    """(name, joints) of the test in TESTS that has this pose, or ('', None)."""
    for name, joints in TESTS.items():
        mm, deg = pose_error(pose, fk(joints))
        if mm < 0.2 and deg < MAX_ANGLE_DEG:
            return name, joints
    return '', None


def angles(theta):
    return ''.join(f'{t if abs(t) > 5e-4 else 0.0:10.3f}' for t in theta)


def run_test(target):
    """The whole test for one typed hand pose. Returns False if the simulation was stopped."""
    draw_dot(target[:3, 3])
    solutions = ik(target, WRIST_TOL, ELBOW_TOL)
    valid = [within_limits(s) for s in solutions]
    name, known = known_test(target)
    found = [n for n, s in enumerate(solutions, 1) if known and same_joints(s, known)]

    robot.log(f'\n=== IK input: final hand pose   {name} ===')
    robot.log(f'{"":6s}{"x":>10s}{"y":>10s}{"z":>10s}')
    for label, col in (('u', 0), ('v', 1), ('w', 2), ('q [m]', 3)):
        robot.log(f'{label:6s}' + ''.join(f'{c if abs(c) > 5e-5 else 0.0:10.4f}' for c in target[:3, col]))

    robot.log(f'=== IK output: {len(solutions)} solutions, {sum(valid)} within the joint limits ===')
    robot.log('  #' + ''.join(f'{"theta" + str(i):>10s}' for i in range(1, 7)) + '   [deg]')
    proposals = []                  # the same list for the choice dialog
    for n, (s, ok) in enumerate(zip(solutions, valid), 1):
        label = 'REACHABLE' if ok else 'NOT REACHABLE'
        robot.log(f'{n:3d}{angles(s)}   {label}')
        proposals.append(f'{n})   ' + ',  '.join(f'{t if abs(t) > 5e-3 else 0.0:.2f}' for t in s) + f'   {label}')
    if any(is_singular(s) for s in solutions):
        robot.log('Wrist singularity (theta5 = 0): infinitely many solutions, only theta4 + theta6 is fixed. '
                  'theta4 = 0 is listed.')

    allowed = [n for n, ok in enumerate(valid, 1) if ok]
    while True:
        # The user chooses which of the listed solutions the robot demonstrates
        shown = []
        while allowed and not shown:
            result, text = ask(sim.dlgstyle_input, '&&n'.join(  # &&n = new line in a CoppeliaSim dialog
                ['Solutions (theta1, theta2, theta3, theta4, theta5, theta6) in degrees:', '', *proposals, '',
                 f'Which to show? Type numbers separated by commas ({", ".join(map(str, allowed))}), or all:']), 'all')
            if result is None:  # simulation stopped
                return False
            if result != sim.dlgret_ok:  # dialog closed with X
                return True
            shown = read_choice(text, allowed, len(solutions))

        if shown:
            robot.log(f'=== Solution(s) {", ".join(map(str, shown))}, measured in CoppeliaSim ===')
        failed = []                 # numbers of the shown solutions that miss the typed pose
        for n in shown:
            if not move_smoothly(solutions[n - 1]):
                return False
            measured = robot.pose_in_base(robot.connection)
            mm, deg = pose_error(measured, target)
            if mm > MAX_POSITION_MM or deg > MAX_ANGLE_DEG:
                failed.append(n)
            x, y, z = (c if abs(c) > 5e-5 else 0.0 for c in measured[:3, 3])
            robot.log(f'{n:3d}   q = ({x:.4f}, {y:.4f}, {z:.4f})   position error {mm:.4f} mm   '
                      f'orientation error {deg:.4f} deg   {"TARGET MISSED" if n in failed else "target reached"}')
            if not wait(PAUSE):
                return False

        # Desired result
        robot.log('=== Desired result ===')
        if known:
            robot.log(f'known joints:     {angles(known)}')
            for n in found:
                robot.log(f'IK solution {n}:    {angles(solutions[n - 1])}')
        if known and not found:
            robot.log('FAIL: the known joints are not among the IK solutions.')
        elif failed:
            robot.log(f'FAIL: solution(s) {failed} do not reach the typed pose.')
        elif not solutions:
            robot.log('NO SOLUTION: the pose is out of reach of the robot.')
        elif not allowed:
            robot.log('NO SOLUTION: every solution is outside the joint limits.')
        else:
            reached = (f'all {len(allowed)} solutions within the limits reach' if len(shown) == len(allowed)
                       else f'the shown solution(s) {", ".join(map(str, shown))} reach')
            robot.log('PASS: ' + (f'the known joints are solution {found[0]}, and ' if known else '')
                      + f'{reached} the typed pose.')
        if not allowed:
            return True

        result, _ = ask(sim.dlgstyle_yes_no, 'Show another solution of this pose?')
        if result is None:  # simulation stopped
            return False
        if result != sim.dlgret_yes:
            return True


def read_choice(text, allowed, count):
    """Dialog text -> numbers of the solutions to show; empty (with the reason in the console) if not valid."""
    if text.strip().lower() == 'all':
        return allowed
    try:
        shown = [int(v) for v in text.replace(';', ',').split(',') if v.strip()]
    except ValueError:
        shown = []
    if not shown:
        robot.log(f'Could not read "{text}". Type solution numbers, e.g. 1, 3, or all.')
    for n in shown:
        if n not in allowed:
            robot.log(f'Solution {n} is outside the joint limits, the robot cannot show it. Try again.'
                      if 1 <= n <= count else f'There is no solution {n}. Try again.')
            return []
    return list(dict.fromkeys(shown))


def ask(style, text, initial=''):
    """Show a dialog and wait for the answer. Returns (result, typed text), or (None, '') if the simulation stops."""
    dialog = sim.displayDialog(TITLE, text, style, False, initial)
    while sim.getSimulationState() != sim.simulation_stopped:
        result = sim.getDialogResult(dialog)
        if result != sim.dlgret_still_open:
            typed = sim.getDialogInput(dialog) if style == sim.dlgstyle_input else ''
            sim.endDialog(dialog)
            return result, typed
        time.sleep(0.1)
    sim.endDialog(dialog)
    return None, ''


def session():
    """One simulation run: ask for the hand pose, run the test, then ask whether to test another pose."""
    last = FIRST
    robot.log('Simulation running: enter the hand pose in the dialog.')
    while True:
        result, text = ask(sim.dlgstyle_input, PROMPT, last)
        if result != sim.dlgret_ok:  # simulation stopped, or dialog closed with X
            break
        last = text
        target = read_pose(text)
        if target is None:  # invalid input: ask again right away
            continue
        if not run_test(target):  # simulation stopped during the test
            break
        result, _ = ask(sim.dlgstyle_yes_no, 'Test another pose?')
        if result != sim.dlgret_yes:
            break
    if sim.getSimulationState() != sim.simulation_stopped:
        robot.log('Done. The robot stays in this pose: press Stop to return it home (then Run to start again).')
    while sim.getSimulationState() != sim.simulation_stopped:
        time.sleep(0.2)
    clear_dot()
    robot.log('Simulation stopped: the robot is back at its start pose. Press Run to try again.')


def main():
    # The model's own demo script moves the arm when the simulation runs: switch it off during this test
    demo_script = sim.getObject('/IRB4600/Script', {'noError': True})
    demo_was_disabled = demo_script == -1 or sim.getBoolProperty(demo_script, 'scriptDisabled')
    if demo_script != -1:
        sim.setBoolProperty(demo_script, 'scriptDisabled', True)
    clear_dot()  # leftover from an earlier run
    try:
        robot.log('\nIK test ready: press Run in CoppeliaSim. (Ctrl+C in the terminal to quit.)')
        while True:
            if sim.getSimulationState() != sim.simulation_stopped:
                session()
            time.sleep(0.2)
    except KeyboardInterrupt:
        print('\nQuitting the IK test.')
    finally:
        clear_dot()
        if demo_script != -1:
            sim.setBoolProperty(demo_script, 'scriptDisabled', demo_was_disabled)


if __name__ == '__main__':
    main()
