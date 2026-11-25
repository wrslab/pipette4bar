"""Stage 2: minimize the largest pin force of FB1, keeping the straightness of stage 1.

Straightness depends only on f and p (see the lower bound of the first step), so many linkages share the stage-1 cost. Among them, pick
the one whose largest pin force over the FB1 working stroke is smallest:
    min  s
    s.t. all constraints of opt_slsqp_refine (end heights, monotonic, 40..140 deg, joint x range, keep-out, buffer,
         |A1A2|), straightness of each four-bar <= stage-1 value + TOL,
         |F_AB| <= s  (pins A and B, and the motor shaft O1 carries the same force),
         |R_O2| <= s  (rocker pivot),
         motor torque <= T_MAX
Loads: 50 N vertical on the press point (flat button, no friction), as in the paper. Sign variables
(sigma1, sigma2, d) are kept from each start point.

usage: python opt_force.py start.npy [more.npy ...]     writes <start>_force.npy, prints a comparison
"""
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F
import opt_slsqp_refine as R

HERE = Path(__file__).resolve().parent
F_PRESS = 50.                  # N, vertical on the FB1 press point
T_MAX = 3.56                   # N m: what the current prototype needs and survived 100 cycles with
TOL = 0.1                      # mm, allowed straightness loss per four-bar vs stage 1
E_REF = R.straightness_cont(np.load(HERE / 'results' / 'four_bar_result_x25_c80_lo-12.5_buf4.5_slsqp.npy'))   # stage-1 optimum (the drivers set it again)
N_FORCE = 181                  # motor samples for the force evaluation


def cr(r, v):
    return r[..., 0] * v[..., 1] - r[..., 1] * v[..., 0]


def fb1_loads(x, n=N_FORCE):
    """over the FB1 working stroke: coupler force N (>0 tension), pivot reaction |R_O2|, motor torque (N m)"""
    x1, _, th0, _, d, rng = F.split(x)
    s = F.solve_fourbar(x1, F.motor_angles(th0, d, rng, n))
    A, B, P, O2 = s['A'], s['B'], s['P'], s['O2']
    u = (B - A) / np.linalg.norm(B - A, axis=1)[:, None]
    Fp = np.array([0., F_PRESS])
    Nab = cr(P - O2, Fp) / cr(B - O2, u)
    RO2 = np.linalg.norm(Fp - Nab[:, None] * u, axis=1)
    T = np.abs(cr(A, Nab[:, None] * u)) / 1000
    # fixed grid of press heights over the working stroke (same length every call, smooth in x)
    o = np.argsort(P[:, 1])
    y = np.linspace(min(F.FB1_WORK), max(F.FB1_WORK), 41)
    return tuple(np.interp(y, P[o, 1], v[o]) for v in (Nab, RO2, T))


def stage2(x0):
    x0 = np.asarray(x0, float).copy()
    _, ineq1, eq1 = R.make_problem(x0)
    t = [E_REF[0] + TOL, E_REF[1] + TOL]
    nf = len(R.FREE)
    zfull = lambda z: np.r_[z[:nf], t, 1e3]          # stage-1 vector with the straightness slacks fixed

    def loads(z):
        return fb1_loads(R.full(zfull(z), x0)[0])

    def ineq(z):
        Nab, RO2, T = loads(z)
        s = z[nf]
        if len(Nab) == 0:
            return np.r_[ineq1(zfull(z)), -1.]
        return np.r_[ineq1(zfull(z)), s * s - Nab ** 2, s * s - RO2 ** 2, T_MAX - T]

    Nab, RO2, _ = fb1_loads(x0)
    z0 = np.r_[x0[R.FREE], max(np.abs(Nab).max(), RO2.max()) if len(Nab) else 300.]
    bounds = [F.BOUNDS[i] for i in R.FREE] + [(0., None)]
    res = minimize(lambda z: z[nf], z0, method='SLSQP', bounds=bounds,
                   constraints=[dict(type='ineq', fun=ineq), dict(type='eq', fun=lambda z: eq1(zfull(z)))],
                   options=dict(maxiter=400, ftol=1e-9))
    x = R.full(zfull(res.x), x0)[0]
    viol = max(np.max(np.maximum(-ineq(res.x), 0)), np.max(np.abs(eq1(zfull(res.x)))))
    return x, res, viol


def summary(name, x):
    Nab, RO2, T = fb1_loads(x, 2001)
    e = R.straightness_cont(x)
    x1, x2, th0, dl, d, rng = F.split(x)
    s1, s2 = F.solve_dual(x, 2001)
    mu = [np.degrees([s['mu'].min(), s['mu'].max()]) for s in (s1, s2)]
    print(f'{name:22s} AB {np.abs(Nab).max():5.0f} N ({"tension" if Nab[np.argmax(np.abs(Nab))] > 0 else "compr."}), '
          f'O2 {RO2.max():5.0f} N, torque max {T.max():.2f} N m, straightness {e[0]:.2f} / {e[1]:.2f} mm, '
          f'mu1 {mu[0][0]:.0f}-{mu[0][1]:.0f}, mu2 {mu[1][0]:.0f}-{mu[1][1]:.0f}, stroke {np.degrees(rng):.1f} deg')


if __name__ == '__main__':
    print(f'stage-1 straightness {E_REF[0]:.2f} / {E_REF[1]:.2f} mm, allowed +{TOL} mm; torque <= {T_MAX} N m')
    for p in map(Path, sys.argv[1:]):
        x0 = np.load(p)
        summary(p.stem + ' (start)', x0)
        x, res, viol = stage2(x0)
        summary(p.stem + ' -> stage 2', x)
        print(f'   {res.nit} iterations, {res.message}, max violation {viol:.1e}')
        if viol < 1e-4:
            np.save(p.with_name(p.stem + '_force.npy'), x)
