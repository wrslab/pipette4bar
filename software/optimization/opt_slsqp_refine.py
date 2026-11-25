"""Refine a four_bar_opt result with SLSQP: the penalties of four_bar_opt.cost become explicit constraints.

four_bar_opt.cost adds every requirement as a weighted penalty (max(...), max(., 0)), which is not smooth, so only
differential evolution (DE) can be used. Here the same problem is written as a smooth nonlinear program:

    min   t1 + t2 + W_F * t_f
    s.t.  |x_P(y) + 30| <= t_k        straightness on the working stroke W_k
          end y of P_k at both ends of the sweep            (equality, was W_END penalty)
          P_k,y monotonic along the sweep                    (was W_MONO)
          40 deg <= mu_k <= 140 deg                          (was W_MU, also guarantees assembly)
          A_k,x >= 0, joints A, B inside JOINT_X_RANGE       (was W_CRANK_DIR, W_JOINT_X)
          coupler A_kB_k outside the keep-out circle R_CLEAR (was W_CLEAR)
          buffer >= BUFFER, |A1A2| >= A_SEP_MIN             (was W_BUFFER, W_A_SEP)
          f_k <= t_f, variable bounds as in four_bar_opt

Straightness: P_k lies on the rocker, so it moves on the circle centre O2 = (0, f_k), radius p_k. While P stays on the
left half (x_P <= 0, also a constraint) and covers W_k, its x at height y is -sqrt(p_k^2 - (y - f_k)^2): the
straightness depends only on f_k and p_k and is written on a fixed y grid instead of the sample mask of the DE cost.

The discrete choices (sigma_1, sigma_2, d) are kept from the start point; the result is checked with the original
four_bar_opt.cost, so the numbers compare directly with DE.

usage (TIP_R / SHARE_F through the same environment variables as four_bar_opt, FB_TIP_R and FB_SHARE_F):
    python opt_slsqp_refine.py start.npy [more.npy ...]
writes <start>_slsqp.npy next to each start file.
"""
import sys
from pathlib import Path
import numpy as np
from scipy.optimize import minimize
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F

N = len(F.FB_BOUNDS)                            # 7 per four-bar
I_S1, I_S2, I_DIR = 6, 13, 16                   # sign variables, fixed from the start point
FREE = [i for i in range(len(F.BOUNDS)) if i not in (I_S1, I_S2, I_DIR) and not (F.SHARE_F and i == N)]
NY = 41                                         # y grid on each working stroke for the straightness constraint
COS_MU = np.cos(F.MU_MIN)


def full(z, x0):
    """optimization vector z = [free variables..., t1, t2, t_f] -> full x (18) and slacks"""
    x = x0.copy()
    x[FREE] = z[:len(FREE)]
    if F.SHARE_F:
        x[N] = x[0]
    return x, z[len(FREE):]


def fb_ineq(xk, sol, ydir, y_work, t):
    """inequality constraints (>= 0) of one four-bar"""
    f, a, b, c, p = xk[:5]
    P, A, B = sol['P'], sol['A'], sol['B']
    y = np.linspace(min(y_work), max(y_work), NY)
    r2 = p * p - (y - f) ** 2
    xs = np.sqrt(np.maximum(r2, 1e-9))                     # |x_P| at height y on the left half of the circle
    d2 = np.sum((np.array([0., f]) - A) ** 2, axis=1)
    cos_mu = (b * b + c * c - d2) / (2 * b * c)             # unclipped, smooth
    dab = B - A
    tt = np.clip(-np.einsum('ij,ij->i', A, dab) / np.einsum('ij,ij->i', dab, dab), 0., 1.)
    closest = A + tt[:, None] * dab
    lo, hi = F.JOINT_X_RANGE
    return np.concatenate([
        r2 - 0.25,                                          # the circle reaches every height of W_k
        t - (xs + F.X_LINE), t + (xs + F.X_LINE),           # |x_P + 30| <= t, x_P = -xs
        -P[:, 0],                                           # P on the left half
        ydir * np.diff(P[:, 1]),                            # monotonic
        COS_MU - cos_mu, COS_MU + cos_mu,                   # MU_MIN <= mu <= pi - MU_MIN
        A[:, 0] * np.sin(F.CRANK_ANG_MAX) - A[:, 1] * np.cos(F.CRANK_ANG_MAX),   # crank angle <= CRANK_ANG_MAX
        A[:, 0] - lo, hi - A[:, 0], B[:, 0] - lo, hi - B[:, 0],
        np.sum(closest ** 2, axis=1) - F.R_CLEAR ** 2,      # keep-out circle
    ] + ([F.b_button_gap(sol)] if F.B_BTN_CLEAR > 0 and ydir < 0 else []))   # fb1 B boss off the button head


def make_problem(x0):
    def ineq(z):
        x, (t1, t2, tf) = full(z, x0)
        x1, x2 = F.split(x)[:2]
        s1, s2 = F.solve_dual(x)
        g1, g2 = F.buffer_gaps(s1, s2)
        return np.concatenate([
            fb_ineq(x1, s1, -1, F.FB1_WORK, t1), fb_ineq(x2, s2, +1, F.FB2_WORK, t2),
            [g1 - F.BUFFER, g2 - F.BUFFER, F.a_sep(s1, s2) ** 2 - F.A_SEP_MIN ** 2, tf - x1[0], tf - x2[0]]])

    def eq(z):
        s1, s2 = F.solve_dual(full(z, x0)[0])
        return np.array([s1['P'][0, 1] - F.FB1_Y[0], s1['P'][-1, 1] - F.FB1_Y[1],
                         s2['P'][0, 1] - F.FB2_Y[0], s2['P'][-1, 1] - F.FB2_Y[1]])

    def obj(z):
        t1, t2, tf = z[len(FREE):]
        return t1 + t2 + F.W_F * tf

    return obj, ineq, eq


def straightness(x):
    """max |x_P + 30| inside the working stroke, as in four_bar_opt.report"""
    out = []
    for sol, w in zip(F.solve_dual(x), (F.FB1_WORK, F.FB2_WORK)):
        m = F.work_mask(sol['P'], w)
        out.append(np.max(np.abs(sol['P'][m, 0] - F.X_LINE)) if m.any() else np.nan)
    return out


def straightness_cont(x):
    """the same on a fine y grid of the arc: the 91 motor samples of the DE cost can step over the ends of W_k,
    so the sampled number can be lower than the true one (DE then exploits this)"""
    out = []
    for xk, w in zip(F.split(x)[:2], (F.FB1_WORK, F.FB2_WORK)):
        f, p = xk[0], xk[4]
        y = np.linspace(min(w), max(w), 2001)
        out.append(np.max(np.abs(np.sqrt(np.maximum(p * p - (y - f) ** 2, 0)) + F.X_LINE)))
    return out


def true_cost(x):
    """four_bar_opt.cost with the sampled straightness replaced by the continuous one"""
    return F.cost(x) - sum(straightness(x)) + sum(straightness_cont(x))


def refine(x0, callback=None):
    x0 = np.asarray(x0, float).copy()
    e1, e2 = straightness(x0)
    x1, x2 = F.split(x0)[:2]
    z0 = np.r_[x0[FREE], e1 + 0.5, e2 + 0.5, max(x1[0], x2[0])]      # slacks start feasible
    bounds = [F.BOUNDS[i] for i in FREE] + [(0., None), (0., None), (None, None)]
    obj, ineq, eq = make_problem(x0)
    res = minimize(obj, z0, method='SLSQP', bounds=bounds,
                   constraints=[dict(type='ineq', fun=ineq), dict(type='eq', fun=eq)],
                   options=dict(maxiter=500, ftol=1e-10), callback=callback)
    x, _ = full(res.x, x0)
    viol = max(np.max(np.maximum(-ineq(res.x), 0)), np.max(np.abs(eq(res.x))))
    return x, res, viol


def main(paths):
    for path in map(Path, paths):
        x0 = np.load(path)
        x, res, viol = refine(x0)
        c0, c1 = true_cost(x0), true_cost(x)
        e0, e1 = straightness_cont(x0), straightness_cont(x)
        s0, s1 = straightness(x0), straightness(x)
        print('=' * 72)
        print(f'{path.name}: SLSQP {res.message} ({res.nit} iterations), max constraint violation {viol:.2e}')
        print(f'  cost (continuous straightness)  DE {c0:8.4f}  ->  SLSQP {c1:8.4f}')
        print(f'  cost (four_bar_opt.cost, 91 samples)  DE {F.cost(x0):8.4f}  ->  SLSQP {F.cost(x):8.4f}')
        print(f'  straightness FB1 / FB2, continuous  DE {e0[0]:.3f} / {e0[1]:.3f}  ->  SLSQP {e1[0]:.3f} / {e1[1]:.3f} mm')
        print(f'  straightness FB1 / FB2, sampled     DE {s0[0]:.3f} / {s0[1]:.3f}  ->  SLSQP {s1[0]:.3f} / {s1[1]:.3f} mm')
        out = path.with_name(path.stem + '_slsqp.npy')
        if c1 <= c0 and viol < 1e-6:
            np.save(out, x)
            print(f'  saved {out}')
            F.report(x)
        else:
            print('  not better or not feasible, nothing saved')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
