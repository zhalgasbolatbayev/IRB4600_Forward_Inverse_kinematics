"""Screw displacement matrices A1..A6 and hand pose [u v w q] of the IRB-4600 (Successive Screw
Displacements), with an interactive check in CoppeliaSim.

1. Builds every A_i from the lecture formulas (a11 .. a34) with s_i and s_oi from Table 1 (t = 0, revolute).
2. Computes q = A1 A2 A3 A4 A5 A6 q0, applying the matrices from A6 back to A1 (premultiplication,
   fixed Joint 1 frame), and the orientation u = R u0, v = R v0, w = R w0 with R = R1 R2 ... R6
   (the rotation parts of the A_i). Also prints the results as LaTeX for the report.
3. Sanity checks: every A_i = I at theta_i = 0, every A_i leaves its own axis point s_oi in place,
   q = q0 and u, v, w = u0, v0, w0 at home, and u, v, w stay a right-handed set of unit vectors.
4. CoppeliaSim demo: press Run in CoppeliaSim and type the 6 joint angles in the dialog. The robot moves
   smoothly to that pose, and the console shows q, u, v, w from this FK next to the values measured in
   CoppeliaSim, with the differences and their percentages. A Yes/No dialog then asks whether to enter
   another pose.

Requires sympy (pip install sympy) and CoppeliaSim open with the simulation stopped.

    python fk_A_matrices_q.py        (then press Run in CoppeliaSim; Ctrl+C here to quit)
"""
import json
import math
import time

import numpy as np
import sympy as sp

from irb4600_api import IRB4600

th = sp.symbols('theta1:7', real=True)   # theta1 .. theta6
a1, a2, a3, a4, a5, a6 = sp.symbols('a1:7', positive=True)
H = a1 + a3 + a4                          # height of the forearm line (J4 / J6 axis)

# Table 1: screw axis s_i and a point s_oi on it (home position, fixed Joint 1 frame)
TABLE1 = [
    ((0, 0, 1), (0, 0, 0)),
    ((0, 1, 0), (a2, 0, a1)),
    ((0, 1, 0), (a2, 0, a1 + a3)),
    ((1, 0, 0), (0, 0, H)),
    ((0, 1, 0), (a2 + a5, 0, H)),
    ((1, 0, 0), (0, 0, H)),
]
Q0 = sp.Matrix([a2 + a5 + a6, 0, H])      # hand point at home
U0, V0, W0 = sp.Matrix([0, 0, -1]), sp.Matrix([0, 1, 0]), sp.Matrix([1, 0, 0])  # hand axes at home

# Numerical values of a_i [m] (Table 2)
A_VALUES = {a1: 0.3355, a2: 0.175, a3: 1.095, a4: 0.175, a5: 1.270, a6: 0.1349}


def screw_matrix(s, so, theta, t=0):
    """A_i from the lecture formulas a11 .. a34."""
    sx, sy, sz = s
    sox, soy, soz = so
    c, sn = sp.cos(theta), sp.sin(theta)
    v = 1 - c
    a11 = (sx**2 - 1) * v + 1
    a12 = sx * sy * v - sz * sn
    a13 = sx * sz * v + sy * sn
    a21 = sy * sx * v + sz * sn
    a22 = (sy**2 - 1) * v + 1
    a23 = sy * sz * v - sx * sn
    a31 = sz * sx * v - sy * sn
    a32 = sz * sy * v + sx * sn
    a33 = (sz**2 - 1) * v + 1
    a14 = t * sx - sox * (a11 - 1) - soy * a12 - soz * a13
    a24 = t * sy - sox * a21 - soy * (a22 - 1) - soz * a23
    a34 = t * sz - sox * a31 - soy * a32 - soz * (a33 - 1)
    A = sp.Matrix([[a11, a12, a13, a14], [a21, a22, a23, a24], [a31, a32, a33, a34], [0, 0, 0, 1]])
    return A.applyfunc(sp.simplify)


def short(expr):
    """Print cos(theta_i) as c_i, sin(theta_i) as s_i, cos(theta2+theta3) as c23, ..."""
    rep = {}
    for i in range(6):
        rep[sp.cos(th[i])] = sp.Symbol(f'c{i + 1}')
        rep[sp.sin(th[i])] = sp.Symbol(f's{i + 1}')
    rep[sp.cos(th[1] + th[2])] = sp.Symbol('c23')
    rep[sp.sin(th[1] + th[2])] = sp.Symbol('s23')
    return expr.xreplace(rep)


# ------------------------------------------------------------------------------------------------
# 1-3. Symbolic part (terminal)
# ------------------------------------------------------------------------------------------------
A = [screw_matrix(s, so, t) for (s, so), t in zip(TABLE1, th)]
for i, Ai in enumerate(A, 1):
    s, so = TABLE1[i - 1]
    print(f'\nA{i}   s{i} = {s},  s_o{i} = {so}')
    sp.pprint(short(Ai), wrap_line=False)

# q = A1 A2 A3 A4 A5 A6 q0, applied from A6 back to A1
p = sp.Matrix([*Q0, 1])
for Ai in reversed(A):
    p = (Ai * p).applyfunc(lambda e: sp.trigsimp(sp.expand(e)))
q = p[:3, 0].applyfunc(lambda e: sp.collect(sp.trigsimp(e), [a1, a2, a3, a4, a5, a6]))

print('\n\nq = A1 A2 A3 A4 A5 A6 q0     (c_i = cos(theta_i), s_i = sin(theta_i), c23 = cos(theta2+theta3), ...)')
for k, comp in zip('xyz', q):
    print(f'  q_{k} = {short(comp)}')
print('  theta6 appears in q:', any(e.has(th[5]) for e in q), '(q0 lies on the J6 axis, so A6 does not move it)')

# Orientation: R = R1 R2 R3 R4 R5 R6 (rotation parts of the A_i); directions are not translated
R = sp.eye(3)
for Ai in A:
    R = (R * Ai[:3, :3]).applyfunc(lambda e: sp.trigsimp(sp.expand(e)))
u, v, w = [(R * d).applyfunc(sp.trigsimp) for d in (U0, V0, W0)]

print('\nOrientation  u = R u0,  v = R v0,  w = R w0     (R = R1 R2 R3 R4 R5 R6, u0 = (0,0,-1), v0 = (0,1,0), '
      'w0 = (1,0,0))')
for name, vec in (('u', u), ('v', v), ('w', w)):
    for k, comp in zip('xyz', vec):
        print(f'  {name}_{k} = {short(comp)}')
print('  a_i appear in u, v, w:', any(e.has(*A_VALUES) for e in (*u, *v, *w)),
      '(orientation depends only on the joint angles)')

print('\nLaTeX (for the report)')
for name, vec in (('q', q), ('u', u), ('v', v), ('w', w)):
    for k, comp in zip('xyz', vec):
        print(f'{name}_{k} &= {sp.latex(short(comp))} \\\\')

print('\nSanity checks')
zero = {t: 0 for t in th}
print('  A_i = I at theta_i = 0:        ', all(Ai.subs(zero) == sp.eye(4) for Ai in A))
print('  A_i s_oi = s_oi (axis fixed):  ',
      all(sp.simplify(Ai * sp.Matrix([*so, 1]) - sp.Matrix([*so, 1])) == sp.zeros(4, 1)
          for Ai, (_, so) in zip(A, TABLE1)))
print('  q = q0 at home:                ', sp.simplify(q.subs(zero) - Q0) == sp.zeros(3, 1))
print('  u, v, w = u0, v0, w0 at home:  ', (u.subs(zero), v.subs(zero), w.subs(zero)) == (U0, V0, W0))
uvw_numeric = sp.lambdify(th, sp.Matrix.hstack(u, v, w).tolist(), 'math')  # columns u, v, w; theta in rad
rng = np.random.default_rng(0)
ok = True
for _ in range(20):  # random joint sets: unit length, 90 deg apart, u = v x w
    M = np.array(uvw_numeric(*rng.uniform(-np.pi, np.pi, 6)))
    ok &= np.allclose(M.T @ M, np.eye(3)) and np.allclose(np.cross(M[:, 1], M[:, 2]), M[:, 0])
print('  u, v, w orthonormal, u = v x w:', ok, '(20 random joint sets)')
print('\nNumeric q at home [m]:', [round(float(e), 4) for e in q.subs(zero).subs(A_VALUES)])

# ------------------------------------------------------------------------------------------------
# 4. CoppeliaSim demo: Run -> dialog -> FK vs CoppeliaSim in the console
# ------------------------------------------------------------------------------------------------
q_numeric = sp.lambdify(th, list(q.subs(A_VALUES)), 'math')  # q(theta1..theta6) [m], theta in rad

robot = IRB4600()
sim = robot.sim
TITLE = 'IRB-4600 forward kinematics'
PROMPT = 'Enter the 6 joint angles in degrees (J1, J2, J3, J4, J5, J6), separated by commas:'
SPEED = 45.0  # joint speed of the demo motion [deg/s]
DOTS_SIGNAL = 'robt501_fk_dots'     # remembers the green dot handles, so a later run can remove leftovers
CLEAR_SIGNAL = 'robt501_fk_clear'   # set by the "Clear green dots" button in CoppeliaSim
dots = []                           # drawing handles of the green FK dots

# Small CoppeliaSim window with the "Clear green dots" button (a temporary customization script)
PANEL_CODE = f'''sim = require('sim')
simUI = require('simUI')
function sysCall_init()
    ui = simUI.create([[<ui title="FK demo" closeable="false" resizable="false" placement="relative" position="-50,50">
        <button text="Clear green dots" on-click="onClear"/>
    </ui>]])
end
function onClear() sim.setInt32Signal('{CLEAR_SIGNAL}', 1) end
function sysCall_cleanup() if ui then simUI.destroy(ui) end end
'''


def clear_dots():
    """Remove all green dots, also those a previous run left behind."""
    old = sim.getStringSignal(DOTS_SIGNAL)
    for h in set(dots + (json.loads(old) if old else [])):
        try:
            sim.removeDrawingObject(h)
        except Exception:
            pass  # already gone
    dots.clear()
    sim.clearStringSignal(DOTS_SIGNAL)


def poll_clear_button():
    if sim.getInt32Signal(CLEAR_SIGNAL):
        sim.clearInt32Signal(CLEAR_SIGNAL)
        clear_dots()
        robot.log('Green dots cleared.')


def move_smoothly(target):
    """Move all joints together from their current angles to `target` [deg], smooth start and stop.
    Returns False if the simulation is stopped during the motion."""
    start = robot.get_joints_deg()
    duration = max(1.0, max(abs(t - s) for s, t in zip(start, target)) / SPEED)
    t0 = time.time()
    while True:
        k = min(1.0, (time.time() - t0) / duration)
        k = (1 - math.cos(math.pi * k)) / 2  # 0 -> 1 with zero speed at both ends
        robot.set_joints_deg([s + k * (t - s) for s, t in zip(start, target)])
        if k >= 1:
            return True
        if sim.getSimulationState() == sim.simulation_stopped:
            return False
        poll_clear_button()
        time.sleep(0.02)


def check(text):
    """Parse the dialog text, move the robot, compare FK with CoppeliaSim.
    Returns the drawing handle of the FK dot, -1 if the motion was interrupted, None if the input was invalid."""
    try:
        q_deg = [float(v) for v in text.replace(';', ',').split(',') if v.strip()]
    except ValueError:
        robot.log(f'Could not read "{text}". Use numbers separated by commas, e.g. 30, 20, -20, 45, 30, 60')
        return None
    if len(q_deg) != 6:
        robot.log(f'Need 6 angles, got {len(q_deg)}.')
        return None
    for i, v in enumerate(q_deg, 1):
        lim = robot.joint_limits_deg(i)
        if lim and not lim[0] <= v <= lim[1]:
            robot.log(f'J{i} = {v} deg is outside its limits {lim[0]:.0f} .. {lim[1]:.0f} deg. Try again.')
            return None

    robot.log(f'Moving to {q_deg} deg ...')
    if not move_smoothly(q_deg):
        return -1
    pose_sim = robot.pose_in_base(robot.connection)
    q_sim, uvw_sim = pose_sim[:3, 3], pose_sim[:3, :3]  # columns of the CoppeliaSim matrix are u, v, w
    rad = [math.radians(v) for v in q_deg]
    q_fk, uvw_fk = np.array(q_numeric(*rad)), np.array(uvw_numeric(*rad))
    d = q_fk - q_sim
    err = np.linalg.norm(d)
    rel = 100 * err / np.linalg.norm(q_sim)

    robot.log(f'=== FK check: joints = {q_deg} deg ===')
    robot.log(f'{"":22s}{"x [m]":>10s}{"y [m]":>10s}{"z [m]":>10s}')
    robot.log(f'{"q from FK (Python)":22s}{q_fk[0]:10.4f}{q_fk[1]:10.4f}{q_fk[2]:10.4f}')
    robot.log(f'{"q from CoppeliaSim":22s}{q_sim[0]:10.4f}{q_sim[1]:10.4f}{q_sim[2]:10.4f}')
    robot.log(f'{"difference [mm]":22s}{1000 * d[0]:10.3f}{1000 * d[1]:10.3f}{1000 * d[2]:10.3f}')
    robot.log(f'position error |dq| = {1000 * err:.3f} mm  ->  {rel:.4f} % of the distance to the hand'
              f' (agreement {100 - rel:.4f} %)')
    robot.log('(the a_i of Table 2 are rounded to 0.1 mm, which explains a few hundredths of a mm)')

    # Orientation: unit vectors u, v, w of the hand frame
    robot.log(f'{"orientation":22s}{"x":>10s}{"y":>10s}{"z":>10s}')
    for col, name in enumerate('uvw'):
        f, s = uvw_fk[:, col], uvw_sim[:, col]
        robot.log(f'{name + " from FK (Python)":22s}{f[0]:10.4f}{f[1]:10.4f}{f[2]:10.4f}')
        robot.log(f'{name + " from CoppeliaSim":22s}{s[0]:10.4f}{s[1]:10.4f}{s[2]:10.4f}')
    d_uvw = np.abs(uvw_fk - uvw_sim).max()
    angle = math.degrees(math.acos(np.clip((np.trace(uvw_fk.T @ uvw_sim) - 1) / 2, -1, 1)))
    robot.log(f'orientation error = {angle:.4f} deg; largest u/v/w component difference {d_uvw:.1e}'
              f'  ->  {100 * d_uvw:.4f} % of a unit vector (agreement {100 - 100 * d_uvw:.4f} %)')

    # Green dot at the FK prediction: it should sit on the hand point in the 3D view
    base = np.array(sim.getObjectMatrix(robot.joints[0], sim.handle_world)).reshape(3, 4)
    p_world = base[:, :3] @ q_fk + base[:, 3]
    dot = sim.addDrawingObject(sim.drawing_spherepts, 0.04, 0, -1, 1, [0, 1, 0])
    sim.addDrawingObjectItem(dot, p_world.tolist())
    dots.append(dot)
    sim.setStringSignal(DOTS_SIGNAL, json.dumps(dots))
    return dot


def ask(style, text, initial=''):
    """Show a dialog and wait for the answer. Returns (result, typed text), or (None, '') if the simulation stops."""
    dialog = sim.displayDialog(TITLE, text, style, False, initial)
    while sim.getSimulationState() != sim.simulation_stopped:
        result = sim.getDialogResult(dialog)
        if result != sim.dlgret_still_open:
            typed = sim.getDialogInput(dialog) if style == sim.dlgstyle_input else ''
            sim.endDialog(dialog)
            return result, typed
        poll_clear_button()
        time.sleep(0.1)
    sim.endDialog(dialog)
    return None, ''


def session():
    """One simulation run: ask for a pose, show the check, then ask whether to enter another pose."""
    last = '30, 20, -20, 45, 30, 60'
    robot.log('Simulation running: enter the joint angles in the dialog.')
    while True:
        result, typed = ask(sim.dlgstyle_input, PROMPT, last)
        if result != sim.dlgret_ok:  # simulation stopped, or dialog closed with X
            break
        last = typed
        dot = check(typed)
        if dot is None:  # invalid input: ask again right away
            continue
        if dot == -1:  # simulation stopped during the motion
            break
        result, _ = ask(sim.dlgstyle_yes_no, 'Enter another pose?')
        if result != sim.dlgret_yes:
            break
    if sim.getSimulationState() != sim.simulation_stopped:
        robot.log('Done. The robot stays in this pose: press Stop to return it home (then Run to start again).')
    while sim.getSimulationState() != sim.simulation_stopped:
        poll_clear_button()
        time.sleep(0.2)
    clear_dots()
    robot.log('Simulation stopped: the robot is back at its start pose. Press Run to try again.')


# The model's own demo script moves the arm when the simulation runs: switch it off during this demo
demo_script = sim.getObject('/IRB4600/Script', {'noError': True})
demo_was_disabled = demo_script == -1 or sim.getBoolProperty(demo_script, 'scriptDisabled')
if demo_script != -1:
    sim.setBoolProperty(demo_script, 'scriptDisabled', True)
clear_dots()  # leftovers from an earlier run
sim.clearInt32Signal(CLEAR_SIGNAL)
panel = sim.createScript(sim.scripttype_customization, PANEL_CODE)

try:
    robot.log('\nFK demo ready: press Run in CoppeliaSim. (Ctrl+C in the terminal to quit.)')
    while True:
        if sim.getSimulationState() != sim.simulation_stopped:
            session()
        poll_clear_button()
        time.sleep(0.2)
except KeyboardInterrupt:
    print('\nQuitting the FK demo.')
finally:
    clear_dots()
    try:
        sim.removeObjects([panel])
    except Exception:
        pass  # CoppeliaSim removes the panel but may still report an error
    if demo_script != -1:
        sim.setBoolProperty(demo_script, 'scriptDisabled', demo_was_disabled)
