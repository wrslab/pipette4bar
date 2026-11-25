"""
Dual four-bar (fb1, fb2) synthesis: both rocker points move approximately along y on x = X_LINE,
in opposite directions, over one motor sweep A -> B:
    A: fb2 fully pressed (y = FB2_WORK[1]), fb1 at its top
    fb2 working stroke FB2_WORK, then a BUFFER where neither end touches, then fb1 working stroke FB1_WORK
    B: fb1 fully pressed (y = FB1_WORK[1]), fb2 at its top
Each end travels TOTAL = both working strokes + BUFFER. fb1 and fb2 are on different planes,
so they cannot collide with each other.

Coordinate system (units: mm in optimization, m in visualization):
    O1 = (0, 0)       shared crank pivot (motor flange), origin
    O2_k = (0, f_k)   rocker pivot of fb_k, on +y axis
    A  = crank tip,   B = coupler/rocker joint
    P  = working point rigidly attached to the rocker:
         |O2P| = p, angle(O2B -> O2P) = beta
         P is the centre of a ball tip of radius TIP_R[k]; on a flat button the contact is TIP_R[k]
         below P, so FB*_WORK = button heights FB*_BUTTON + TIP_R[k]

Both cranks are fixed on the same flange:
    theta_fb1 = theta,  theta_fb2 = theta + delta
The motor turns theta from theta0 by motor_range (direction dirn = +-1) and back.

Per-linkage variables [f, a, b, c, p, beta, sigma]
    f     frame            20 ~ 100
    a     crank            10 ~ 30
    b     connecting rod   10 ~ 60
    c     rocker           10 ~ 50
    p     |O2P|            10 ~ 50
    beta  offset angle     -pi ~ pi
    sigma assembly branch  {-1, +1}
Shared variables [theta0, delta, dirn, motor_range]

Note: P is on the rocker, so it moves on an arc centered at O2 (on the y axis);
the straight line x = X_LINE is approximated by an arc segment near x = -p.
"""
import os
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import differential_evolution

# ---------------------------------------------------------------------------
# problem setup
# ---------------------------------------------------------------------------
FB_BOUNDS = [(20., 100.),  # f frame
             (10., 30.),  # a crank
             (10., 60.),  # b connecting rod
             (10., 50.),  # c rocker
             (10., 50.),  # p distance O2->P
             (-np.pi, np.pi),  # beta
             (-1., 1.)]  # sigma (sign taken)
SHARED_BOUNDS = [(-np.pi, np.pi),  # theta0 motor start angle
                 (-np.pi, np.pi),  # delta, fb2 crank angle relative to fb1
                 (-1., 1.),  # dirn, motor turning direction (sign taken)
                 (np.radians(45.), np.pi)]  # motor working stroke (angle)
BOUNDS = FB_BOUNDS + FB_BOUNDS + SHARED_BOUNDS
X_LINE = -30.  # required x of the end points
# motor sweep A -> B: fb1 end moves -y, fb2 end moves +y (lifts); reversed on the way back
FB1_BUTTON = (76.25, 51.25)  # fb1 button surface y: contact -> fully pressed (at the B end of the sweep)
FB2_BUTTON = (46.25, 34.25)  # fb2 button surface y: contact -> fully pressed (at the A end of the sweep)
# fb1, fb2 tip radius: > 0 ball tip, P is the ball centre (TIP_R above the contact);
# < 0 concave spherical cup of radius |TIP_R|, P is the cup centre (|TIP_R| below the contact).
# Env FB_TIP_R="r1,r2" overrides (also reaches the DE worker processes).
TIP_R = tuple(float(v) for v in os.environ.get('FB_TIP_R', '3,4').split(','))
FB1_WORK = tuple(y + TIP_R[0] for y in FB1_BUTTON)  # working stroke of P (ball centre)
FB2_WORK = tuple(y + TIP_R[1] for y in FB2_BUTTON)
BUFFER = 3.  # extra travel between the two working strokes where neither end touches
TOTAL = (FB1_WORK[0] - FB1_WORK[1]) + (FB2_WORK[0] - FB2_WORK[1]) + BUFFER  # travel of each end
FB1_Y = (FB1_WORK[1] + TOTAL, FB1_WORK[1])  # required fb1 end y at A, B
FB2_Y = (FB2_WORK[1], FB2_WORK[1] + TOTAL)  # required fb2 end y at A, B
N_MOTOR = 91  # samples over the motor stroke
MU_MIN = np.radians(40.)  # minimum allowed transmission angle
W_MU = 50.  # weight of transmission-angle penalty (mm / rad)
W_MONO = 20.  # weight of non-monotonic (+y) motion penalty
W_END = 5.  # weight of end point y error at A and B
W_CRANK_DIR = 20.  # weight of crank pointing to -x penalty (cranks must stay at x >= 0)
CRANK_ANG_MAX = np.radians(90.)  # largest crank-pin angle from +x (90: x >= 0; smaller keeps the pins off the centre post)
B_BTN_CLEAR = 0.  # fb1: radius kept free around B (boss radius + gap) against the plunger button head (0: off)
BTN_HALF_W, BTN_HEAD_H = 12.5, 8.35  # button head: plan radius 12.5, dome cap 3.35 + cylinder 5 below its top
O2_CLEAR = 0.  # min distance from O2 to fb1's coupler centre line A1B1 over the stroke (0: off); the O2 pin / boss
               # sticks into the coupler layer, so the straight coupler must pass it by boss radius + half width + gap
W_BUFFER = 5.  # weight of buffer shortage (other end closer than BUFFER to its contact)
SHARE_F = os.environ.get('FB_SHARE_F', '1') == '1'  # fb2 uses fb1's frame length f (fb2's own f is ignored)
W_F = .02  # weight of frame length f (prefer smaller frames), mm / mm
JOINT_X_RANGE = (-15., 20.)  # allowed x of the revolute joints (A, B; O1, O2 are on the y axis) during motion
W_JOINT_X = 20.  # weight of joint x out-of-range penalty
R_CLEAR = 22.   # keep-out circle radius centred at O1 (couplers must stay outside this)
W_CLEAR = 100.  # weight of the keep-out-circle interference penalty (hard constraint)
A_SEP_MIN = 6.  # minimum distance between crank tips A1, A2 (the A pins must clear the other coupler's root)
W_A_SEP = 100.  # weight of the crank-tip separation penalty (hard constraint)


def split(x):
    """x -> (fb1 params, fb2 params, theta0, delta, dirn, motor_range)"""
    x = np.asarray(x)
    n = len(FB_BOUNDS)
    x1, x2 = x[:n], x[n:2 * n]
    if SHARE_F:
        x2 = x2.copy()
        x2[0] = x1[0]
    return (x1, x2, x[2 * n], x[2 * n + 1],
            (1. if x[2 * n + 2] >= 0 else -1.), x[2 * n + 3])


def motor_angles(theta0, dirn, motor_range, n=N_MOTOR):
    return theta0 + dirn * np.linspace(0, motor_range, n)


# ---------------------------------------------------------------------------
# kinematics
# ---------------------------------------------------------------------------
def solve_fourbar(x, thetas):
    """
    x: [f, a, b, c, p, beta, sigma]
    returns dict with A, B, P (N,2), transmission angle mu (N,), valid flag
    valid=False if the linkage cannot be assembled for some crank angle
    """
    f, a, b, c, p, beta, sigma = x
    sigma = 1. if sigma >= 0 else -1.
    o2 = np.array([0., f])
    A = np.stack([a * np.cos(thetas), a * np.sin(thetas)], axis=1)
    v = o2 - A  # A -> O2
    d = np.linalg.norm(v, axis=1)
    # circle(A, b) ∩ circle(O2, c)
    l = (b ** 2 - c ** 2 + d ** 2) / (2 * d)
    h2 = b ** 2 - l ** 2
    valid = bool(np.all(h2 >= 0))
    h = np.sqrt(np.clip(h2, 0, None))
    u = v / d[:, None]
    n = np.stack([-u[:, 1], u[:, 0]], axis=1)
    B = A + l[:, None] * u + sigma * h[:, None] * n
    phi = np.arctan2(B[:, 1] - o2[1], B[:, 0] - o2[0])
    P = o2 + p * np.stack([np.cos(phi + beta), np.sin(phi + beta)], axis=1)
    cos_mu = np.clip((b ** 2 + c ** 2 - d ** 2) / (2 * b * c), -1, 1)
    mu = np.arccos(cos_mu)
    return dict(O1=np.zeros(2), O2=o2, A=A, B=B, P=P, mu=mu, phi=phi, valid=valid)


def solve_dual(x, n=N_MOTOR):
    x1, x2, theta0, delta, dirn, motor_range = split(x)
    thetas = motor_angles(theta0, dirn, motor_range, n)
    return solve_fourbar(x1, thetas), solve_fourbar(x2, thetas + delta)


# ---------------------------------------------------------------------------
# objective
# ---------------------------------------------------------------------------
def work_mask(P, y_work):
    """samples whose y lies inside the working stroke"""
    return (P[:, 1] >= min(y_work)) & (P[:, 1] <= max(y_work))


def b_button_gap(sol):
    """fb1: clearance of the circle (B, B_BTN_CLEAR) to the button head (box x <= X_LINE + BTN_HALF_W, between the
    head top and BTN_HEAD_H below it; ball-tip model: head top = P_y - TIP_R, at most the rest height); < 0: overlap"""
    B, P = sol['B'], sol['P']
    yt = np.minimum(FB1_BUTTON[0], P[:, 1] - TIP_R[0])
    dx = B[:, 0] - (X_LINE + BTN_HALF_W)
    dy = np.maximum(np.maximum(yt - BTN_HEAD_H - B[:, 1], B[:, 1] - yt), 0.)
    return np.where(dy > 0, np.sqrt(np.maximum(dx, 0.) ** 2 + dy ** 2), dx) - B_BTN_CLEAR


def fb_cost(sol, ydir, y_ends, y_work):
    """ydir = -1: end point must move -y over the forward motor stroke, +1: +y
    y_ends: required end point y at the start (A) and end (B) of the sweep
    y_work: working stroke (contact y, fully pressed y); straightness only counts inside it"""
    if not sol['valid']:
        return 1e6
    P = sol['P']
    # straightness: max deviation from x = X_LINE within the working stroke
    in_work = work_mask(P, y_work)
    e_x = np.max(np.abs(P[in_work if in_work.any() else slice(None), 0] - X_LINE))
    # monotonic motion along ydir: penalize any step against it
    dy = ydir * np.diff(P[:, 1])
    e_mono = np.sum(np.maximum(-dy, 0))
    # end point y at A and B
    e_end = abs(P[0, 1] - y_ends[0]) + abs(P[-1, 1] - y_ends[1])
    # transmission angle within [MU_MIN, pi - MU_MIN]
    mu = sol['mu']
    mu_dev = np.maximum(MU_MIN - mu, 0) + np.maximum(mu - (np.pi - MU_MIN), 0)
    # crank angle stays <= CRANK_ANG_MAX over the whole motor stroke (90 deg: crank points to +x)
    A = sol['A']
    e_dir = np.max(np.maximum(-(A[:, 0] * np.sin(CRANK_ANG_MAX) - A[:, 1] * np.cos(CRANK_ANG_MAX)), 0))
    # revolute joints stay within JOINT_X_RANGE
    jx = np.concatenate([sol['A'][:, 0], sol['B'][:, 0]])
    e_jx = np.max(np.maximum(JOINT_X_RANGE[0] - jx, 0) + np.maximum(jx - JOINT_X_RANGE[1], 0))
    # coupler (A -> B) must stay outside the keep-out circle centred at O1 (radius R_CLEAR)
    d_ab = sol['B'] - sol['A']
    t = np.clip(-np.einsum('ij,ij->i', sol['A'], d_ab) / np.einsum('ij,ij->i', d_ab, d_ab), 0., 1.)
    closest = sol['A'] + t[:, None] * d_ab
    e_clear = np.max(np.maximum(R_CLEAR - np.linalg.norm(closest, axis=1), 0.))
    if B_BTN_CLEAR > 0 and ydir < 0:       # fb1's B boss must stay off the button head
        e_clear += np.max(np.maximum(-b_button_gap(sol), 0.))
    if O2_CLEAR > 0 and ydir < 0:          # fb1's coupler must pass the O2 pin / boss
        v = sol['O2'] - sol['A']
        t2 = np.clip(np.einsum('ij,ij->i', v, d_ab) / np.einsum('ij,ij->i', d_ab, d_ab), 0., 1.)
        e_clear += np.max(np.maximum(O2_CLEAR - np.linalg.norm(sol['A'] + t2[:, None] * d_ab - sol['O2'], axis=1), 0.))
    return (e_x + W_MONO * e_mono + W_END * e_end + W_MU * np.max(mu_dev) + W_CRANK_DIR * e_dir
            + W_JOINT_X * e_jx + W_CLEAR * e_clear)


def buffer_gaps(sol1, sol2):
    """height of each end above its contact y at the moment the other end reaches its contact y
    returns (fb1 above FB1_WORK[0] when fb2 leaves its button, fb2 above FB2_WORK[0] when fb1 touches)"""
    y1, y2 = sol1['P'][:, 1], sol2['P'][:, 1]
    s = np.arange(len(y1), dtype=float)
    s1 = np.interp(FB1_WORK[0], y1[::-1], s[::-1])  # y1 decreases along the sweep
    s2 = np.interp(FB2_WORK[0], y2, s)  # y2 increases along the sweep
    return np.interp(s2, s, y1) - FB1_WORK[0], np.interp(s1, s, y2) - FB2_WORK[0]


def a_sep(sol1, sol2):
    """distance A1-A2; both cranks are on the same flange, so it is constant over the stroke"""
    return np.linalg.norm(sol1['A'][0] - sol2['A'][0])


def cost(x):
    sol1, sol2 = solve_dual(x)
    if not (sol1['valid'] and sol2['valid']):
        return 2e6
    gap1, gap2 = buffer_gaps(sol1, sol2)
    e_buffer = max(BUFFER - gap1, 0) + max(BUFFER - gap2, 0)
    e_sep = max(A_SEP_MIN - a_sep(sol1, sol2), 0)
    f_max = max(sol1['O2'][1], sol2['O2'][1])
    return (fb_cost(sol1, -1, FB1_Y, FB1_WORK) + fb_cost(sol2, +1, FB2_Y, FB2_WORK) + W_BUFFER * e_buffer
            + W_A_SEP * e_sep + W_F * f_max)


def optimize(seed=0, maxiter=1000, popsize=30):
    res = differential_evolution(cost, BOUNDS, seed=seed, maxiter=maxiter, popsize=popsize,
                                 tol=0, atol=1e-6, mutation=(0.5, 1.0), recombination=0.9,
                                 init='sobol', polish=True, updating='deferred', workers=-1)
    return res


def report(x):
    x1, x2, theta0, delta, dirn, motor_range = split(x)
    sols = solve_dual(x)
    print("=" * 56)
    print(f"motor: theta0 = {np.degrees(theta0):.2f} deg, range = {np.degrees(motor_range):.1f} deg, "
          f"dir = {'CCW' if dirn > 0 else 'CW'}")
    print(f"fb2 crank offset delta = {np.degrees(delta):.2f} deg")
    gap1, gap2 = buffer_gaps(*sols)
    print(f"buffer: fb1 {gap1:.2f} mm above contact when fb2 leaves, "
          f"fb2 {gap2:.2f} mm above contact when fb1 touches (required >= {BUFFER})")
    print(f"crank tips |A1A2| = {a_sep(*sols):.2f} mm (required >= {A_SEP_MIN})")
    for name, xk, sol, ydir, y_ends, y_work in zip(('fb1', 'fb2'), (x1, x2), sols, (-1, +1),
                                                    (FB1_Y, FB2_Y), (FB1_WORK, FB2_WORK)):
        f, a, b, c, p, beta, sigma = xk
        P = sol['P']
        print(f"--- {name} ---")
        print(f"  frame f = {f:6.2f}  crank a = {a:6.2f}  coupler b = {b:6.2f}  rocker c = {c:6.2f} mm")
        print(f"  |O2P| p = {p:6.2f} mm, beta = {np.degrees(beta):.2f} deg, branch = {'+1' if sigma >= 0 else '-1'}")
        print(f"  P start = ({P[0, 0]:.2f}, {P[0, 1]:.2f}), end = ({P[-1, 0]:.2f}, {P[-1, 1]:.2f}) "
              f"(required y {y_ends[0]} -> {y_ends[1]})")
        print(f"  {'-' if ydir < 0 else '+'}y stroke = {ydir * (P[-1, 1] - P[0, 1]):.2f} mm, "
              f"max |x - ({X_LINE})| = {np.max(np.abs(P[work_mask(P, y_work), 0] - X_LINE)):.3f} mm in work "
              f"({np.max(np.abs(P[:, 0] - X_LINE)):.3f} overall), "
              f"max reverse step = {max((-ydir * np.diff(P[:, 1])).max(), 0):.4f} mm")
        print(f"  mu range = [{np.degrees(sol['mu'].min()):.1f}, {np.degrees(sol['mu'].max()):.1f}] deg")
        crank_ang = np.degrees(np.arctan2(sol['A'][:, 1], sol['A'][:, 0]))
        print(f"  crank angle {crank_ang[0]:.1f} -> {crank_ang[-1]:.1f} deg (min x of A = {sol['A'][:, 0].min():.2f} mm)")
        print(f"  joint x: A in [{sol['A'][:, 0].min():.2f}, {sol['A'][:, 0].max():.2f}], "
              f"B in [{sol['B'][:, 0].min():.2f}, {sol['B'][:, 0].max():.2f}] mm (allowed {JOINT_X_RANGE})")
    print("=" * 56)


# ---------------------------------------------------------------------------
# visualization with `one`
# ---------------------------------------------------------------------------
if __name__ == '__main__':
    res = optimize()
    print(res.message, "cost =", res.fun)
    report(res.x)
    np.save("four_bar_result.npy", res.x)
