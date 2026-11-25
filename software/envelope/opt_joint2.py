"""Joint optimization of the linkage and the two-part FB1 press tip (stage 2 envelope + stage 1 arc).

FB1 tip (rocker frame, reference = full press):
  stage 2 (last 10 mm, 50 N): envelope face. The button top drops L mm per rad of rocker turn,
      y = Y_DOWN + L psi,   psi = rocker turn still to go before full press,
      so the contact normal passes the instant centre I = (O2x - sg L, f): contact near the button axis,
      torque = F L |dphi/dtheta| (virtual work, exact for a frictionless contact).
  stage 1 (first 15 mm, small force): convex arc of radius rho1, tangent to the envelope at the junction (depth 15).
  FB1's p and beta (ball-tip point P) are no longer used: the button motion is set by the tip shape, not by P.
FB2 keeps the ball-tip model (end heights, straightness <= E2_MAX, monotonic).

    min  s
    s.t. stage 2: |F_AB|, |R_O2| <= s (50 N on the button, true contact point and normal), torque <= T_MAX,
                  contact within +-X_S2 of the button axis, envelope radius f - y >= RHO_ENV_MIN
         stage 1: contact angle <= ALPHA_S1, button top monotonic, arc reaches the button
         timing : FB1 virtual height >= rest + BUFFER when FB2 leaves its button;
                  FB2 >= BUFFER above its contact when FB1 first touches
         linkage: 40..140 deg, crank to +x, joint x range, keep-out R22, |A1A2| >= 6, rocker turns monotonically
         FB2    : end heights (equality), straightness <= E2_MAX, monotonic (opt_slsqp_refine.fb_ineq)
         PLA    : s <= PIN_MAX, compressed coupler below Euler / SF;  f <= Y_REST (O2 not above the button top)

Used here as a library: evaluate(x, L, rho1) builds the FB1 tip (envelope + nose) for a given linkage.
"""
import sys, os, json, time
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F
import opt_slsqp_refine as R

HERE = Path(__file__).resolve().parent
JX_HI = float(os.environ.get('JX_HI', '20'))      # upper x limit of the joints A, B (space on the motor side)
F.JOINT_X_RANGE = (F.JOINT_X_RANGE[0], JX_HI)
TAG = '' if JX_HI == 20 else f'_x{JX_HI:g}'
R_BTN, X_BTN = 25., F.X_LINE
Y_REST, Y_DOWN = F.FB1_BUTTON
F_S2, DEPTH_S2 = 50., 15.
PSI_MM = Y_REST - DEPTH_S2 - Y_DOWN          # 10 mm of stage 2
T_MAX, X_S2, ALPHA_S1 = 3.0, 2.0, 25.
RHO_ENV_MIN = 3.0
W_LINK, T_LINK, D_PIN, SF = 8., 6., 3., 3.
PIN_MAX = min(40. * D_PIN * T_LINK, 30. * (W_LINK - D_PIN) * T_LINK) / SF      # 240 N
I_LINK = min(W_LINK * T_LINK ** 3, T_LINK * W_LINK ** 3) / 12
E_PLA = 2500.
E2_MAX = 4.49
NS = 721                                      # sweep samples
NG2, NG1 = 31, 21                             # stage-2 grid (psi), stage-1 grid (button height)
FREE = [i for i in R.FREE if i not in (4, 5)]  # FB1 p, beta unused
L_B, RHO_B = (20., 40.), (3., 60.)
COS_MU = np.cos(F.MU_MIN)


def cr(r, v):
    return r[..., 0] * v[..., 1] - r[..., 1] * v[..., 0]


def rot(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def full(z, x0):
    x = x0.copy()
    x[FREE] = z[:len(FREE)]
    if F.SHARE_F:
        x[7] = x[0]
    return x, z[len(FREE)], z[len(FREE) + 1]


def evaluate(x, L, rho1, ns=NS):
    """everything the constraints and the report need"""
    x1, x2, th0, dl, d, rng = F.split(x)
    th = F.motor_angles(th0, d, rng, ns)
    s1, s2 = F.solve_fourbar(x1, th), F.solve_fourbar(x2, th + dl)
    f = x1[0]
    O2 = s1['O2']
    phi = np.unwrap(s1['phi'])
    sg = 1. if phi[-1] >= phi[-2] else -1.
    psi = sg * (phi[-1] - phi)                            # >= 0, decreasing along the sweep
    psi2 = PSI_MM / L
    # ---- stage 2 on a fixed psi grid
    pg = np.linspace(0., psi2, NG2)
    tg = np.interp(pg, psi[::-1], th[::-1])
    sg2 = F.solve_fourbar(x1, tg)
    h = 1e-5
    dphi = (F.solve_fourbar(x1, tg + h)['phi'] - F.solve_fourbar(x1, tg - h)['phi'])
    dphi = (dphi + np.pi) % (2 * np.pi) - np.pi
    dpdt = np.abs(dphi / (2 * h))
    T2 = F_S2 * L * dpdt / 1000.
    y2 = Y_DOWN + L * pg
    C2 = np.stack([np.full(NG2, X_BTN), y2 - R_BTN], 1)
    I = np.array([O2[0] - sg * L, f])
    n2 = (I - C2) / np.linalg.norm(I - C2, axis=1)[:, None]
    Q2 = C2 + R_BTN * n2
    Fc = (F_S2 / n2[:, 1])[:, None] * n2
    A2, B2 = sg2['A'], sg2['B']
    u = (B2 - A2) / np.linalg.norm(B2 - A2, axis=1)[:, None]
    Nab = cr(Q2 - O2, Fc) / cr(B2 - O2, u)
    RO2 = np.linalg.norm(Fc - Nab[:, None] * u, axis=1)
    Tchk = np.abs(cr(A2, Nab[:, None] * u)) / 1000.
    # ---- junction -> stage-1 arc (rocker reference frame = full press)
    phij = phi[-1] - sg * psi2
    Rj = rot(-(phij - phi[-1]))
    qj, nj = Rj @ (Q2[-1] - O2), Rj @ n2[-1]
    Kref = qj + rho1 * nj
    Kw = O2 + np.einsum('nij,j->ni', np.stack([rot(p - phi[-1]) for p in phi]), Kref)
    dx = Kw[:, 0] - X_BTN
    reach = (rho1 + R_BTN) ** 2 - dx ** 2
    root = np.sqrt(np.maximum(reach, 1e-9))
    y1 = Kw[:, 1] - root + R_BTN                          # button top height the arc would give
    a1 = np.degrees(np.arctan2(dx, root))
    # stage 1 = from the first touch (walking back from the junction until the button top is at rest) to the junction
    kj = int(np.searchsorted(-psi, -psi2))                # first sample at or after the junction
    k = max(kj - 1, 1)
    while k > 0 and y1[k] < Y_REST:
        k -= 1
    s1m = np.zeros(ns, bool)
    s1m[k:kj] = True                                      # samples of stage 1 (plus the one just before the touch)
    k_touch = k + (y1[k] - Y_REST) / (y1[k] - y1[k + 1]) if y1[k] != y1[k + 1] else float(k)
    y1s, a1s = y1[k:kj], a1[k:kj]
    hg = np.linspace(Y_DOWN + PSI_MM, Y_REST, NG1)
    a1g = np.interp(hg, y1s[::-1], a1s[::-1]) if len(y1s) > 1 else np.full(NG1, 90.)
    # the real face in the reference frame: arc from the first-touch contact to the junction, then the envelope
    idx = np.arange(ns, dtype=float)
    kt = int(np.clip(np.floor(k_touch), 0, ns - 2)); w = k_touch - kt
    Kt = (1 - w) * Kw[kt] + w * Kw[kt + 1]
    phit = (1 - w) * phi[kt] + w * phi[kt + 1]
    Ct = np.array([X_BTN, Y_REST - R_BTN])
    qt = rot(-(phit - phi[-1])) @ (Kt - rho1 * (Kt - Ct) / np.linalg.norm(Kt - Ct) - O2)
    a_t, a_j = np.arctan2(*(qt - Kref)[::-1]), np.arctan2(*(qj - Kref)[::-1])
    a_j = a_t + (a_j - a_t + np.pi) % (2 * np.pi) - np.pi
    arc = Kref + rho1 * np.stack([np.cos(np.linspace(a_t, a_j, 15)), np.sin(np.linspace(a_t, a_j, 15))], 1)
    env = np.array([rot(sg * p) @ (q - O2) for p, q in zip(pg, Q2)])   # phi_g - phi_end = -sg psi_g
    face = np.vstack([arc, env])
    # timing
    yP2 = s2['P'][:, 1]
    k_rel = np.interp(F.FB2_WORK[0], yP2, idx)            # FB2 leaves its button (yP2 increasing)
    phir = np.interp(k_rel, idx, phi)
    fw = O2 + face @ rot(phir - phi[-1]).T
    gap1 = np.min(np.linalg.norm(fw - Ct, axis=1)) - R_BTN   # FB1 face clearance to the dome when FB2 leaves
    gap2 = np.interp(k_touch, idx, yP2) - F.FB2_WORK[0]   # FB2 above its contact when FB1 touches
    return dict(s1=s1, s2=s2, th=th, phi=phi, sg=sg, psi=psi, psi2=psi2, pg=pg, tg=tg, T2=T2, y2=y2, Q2=Q2, n2=n2,
                Nab=Nab, RO2=RO2, Tchk=Tchk, Kref=Kref, qj=qj, nj=nj, reach=reach, y1=y1, a1=a1, s1m=s1m, a1g=a1g,
                gap1=gap1, gap2=gap2, k_touch=k_touch, face=face, k_rel=k_rel, blen=np.linalg.norm(A2 - B2, axis=1), f=f)


def linkage_ineq(xk, sol):
    f, a, b, c = xk[:4]
    A, B = sol['A'], sol['B']
    d2 = np.sum((np.array([0., f]) - A) ** 2, axis=1)
    cos_mu = (b * b + c * c - d2) / (2 * b * c)
    dab = B - A
    tt = np.clip(-np.einsum('ij,ij->i', A, dab) / np.einsum('ij,ij->i', dab, dab), 0., 1.)
    closest = A + tt[:, None] * dab
    lo, hi = F.JOINT_X_RANGE
    return np.concatenate([COS_MU - cos_mu, COS_MU + cos_mu, A[:, 0], A[:, 0] - lo, hi - A[:, 0], B[:, 0] - lo,
                           hi - B[:, 0], np.sum(closest ** 2, axis=1) - F.R_CLEAR ** 2])


def make(x0):
    nf = len(FREE)

    def ev(z):
        x, L, rho1 = full(z[:nf + 2], x0)
        return x, L, rho1, evaluate(x, L, rho1)

    def ineq(z):
        x, L, rho1, r = ev(z)
        s = z[nf + 2]
        x1, x2 = F.split(x)[:2]
        euler = np.pi ** 2 * E_PLA * I_LINK / r['blen'] ** 2 / SF
        y1m = np.where(r['s1m'], r['y1'], -1e3)
        mono1 = np.where(r['s1m'][1:] & (r['y1'][1:] < Y_REST + 2 * F.BUFFER), -np.diff(r['y1']), 1.)
        reach = np.where(r['s1m'] & (y1m < Y_REST + 2 * F.BUFFER), r['reach'] - 0.25, 1.)
        return np.concatenate([
            linkage_ineq(x1, r['s1']),
            R.fb_ineq(x2, r['s2'], +1, F.FB2_WORK, E2_MAX),
            -np.diff(r['psi']),                                   # rocker turns monotonically
            s * s - r['Nab'] ** 2, s * s - r['RO2'] ** 2, [PIN_MAX - s],
            T_MAX - r['T2'],
            X_S2 - (r['Q2'][:, 0] - X_BTN), X_S2 + (r['Q2'][:, 0] - X_BTN),
            [r['f'] - (Y_DOWN + PSI_MM) - RHO_ENV_MIN, Y_REST - r['f']],
            euler + r['Nab'],
            ALPHA_S1 - np.abs(r['a1g']),
            mono1, reach,
            [r['gap1'] - F.BUFFER, r['gap2'] - F.BUFFER],
            [F.a_sep(r['s1'], r['s2']) ** 2 - F.A_SEP_MIN ** 2],
        ])

    def eq(z):
        x, L, rho1, r = ev(z)
        P2 = r['s2']['P']
        return np.array([P2[0, 1] - F.FB2_Y[0], P2[-1, 1] - F.FB2_Y[1]])

    bounds = [F.BOUNDS[i] for i in FREE] + [L_B, RHO_B, (0., None)]
    return ev, ineq, eq, bounds, nf


def solve(x0, L0=28.4, rho0=20., maxiter=300):
    x0 = np.asarray(x0, float)
    ev, ineq, eq, bounds, nf = make(x0)
    r = evaluate(x0, L0, rho0)
    z0 = np.r_[x0[FREE], L0, rho0, max(np.abs(r['Nab']).max(), r['RO2'].max())]
    for _ in range(4):                                    # restart from the last point if SLSQP stalls
        res = minimize(lambda z: z[-1], z0, method='SLSQP', bounds=bounds,
                       constraints=[dict(type='ineq', fun=ineq), dict(type='eq', fun=eq)],
                       options=dict(maxiter=maxiter, ftol=1e-9))
        viol = max(np.max(np.maximum(-ineq(res.x), 0)), np.max(np.abs(eq(res.x))))
        if viol < 1e-4 and res.success:
            break
        z0 = res.x
    x, L, rho1 = full(res.x[:nf + 2], x0)
    return x, L, rho1, res, viol, ineq, eq


def report(x, L, rho1):
    r = evaluate(x, L, rho1, 2001)
    x1, x2, th0, dl, d, rng = F.split(x)
    m = r['s1m'] & (r['y1'] <= Y_REST)
    return dict(pin=float(max(np.abs(r['Nab']).max(), r['RO2'].max())), AB=float(np.abs(r['Nab']).max()),
                AB_sign='tension' if r['Nab'][np.argmax(np.abs(r['Nab']))] > 0 else 'compression',
                O2=float(r['RO2'].max()), T=[float(r['T2'].min()), float(r['T2'].max())],
                Tchk=float(np.abs(r['Tchk'] - r['T2']).max()),
                x_s2=[float((r['Q2'][:, 0] - X_BTN).min()), float((r['Q2'][:, 0] - X_BTN).max())],
                alpha1=float(np.abs(r['a1'][m]).max()) if m.any() else None, L=float(L), rho1=float(rho1),
                f=float(x1[0]), a1=float(x1[1]), b1=float(x1[2]), c1=float(x1[3]), stroke=float(np.degrees(rng)),
                gap1=float(r['gap1']), gap2=float(r['gap2']),
                e2=float(R.straightness_cont(x)[1]),
                mu1=[float(np.degrees(r['s1']['mu'].min())), float(np.degrees(r['s1']['mu'].max()))])


if __name__ == '__main__':
    sys.exit('library module: evaluate() is used by gen_case.py (press-tip envelope of the adopted design)')
