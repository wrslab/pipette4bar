"""Kinematics of the two stacked four-bar linkages with the final dimensions (dimensions.npy / dimensions.json).

Planar frame (mm), the same as in the paper and in the built end-effector seen from the front (linkage side): O1 = (0, 0)
is the motor axis (shared crank pivot), the rocker pivot O2 = (0, f) is on +y, +x points from the motor towards the
pipette, and the buttons are pressed along y on the line x = 30. Angles are measured from +x, counter-clockwise
positive. Each linkage k has
    f  frame |O1O2|, a crank |O1A|, b coupler |AB|, c rocker |O2B|, p |O2P|, beta angle (O2B -> O2P), sigma branch
where P is the press point on the rocker (centre of the ball tip). Both cranks are fixed on one flange:
theta_fb1 = theta, theta_fb2 = theta + delta. The motor turns from theta0 by `range` in direction `dirn`; over this
sweep FB1's press point moves down (-y, presses the plunger) while FB2's moves up (releases the tip ejector).
(dimensions.npy is given in this frame; the optimizer itself worked in the mirror image, x -> -x.)

usage: python linkage.py            prints the dimensions and the press-point strokes, writes dimensions.json,
                                    and plots the linkages if matplotlib is installed
"""
import os, json
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
NAMES = ('f', 'a', 'b', 'c', 'p', 'beta', 'sigma')


def split(x):
    """18 values -> (fb1 [f a b c p beta sigma], fb2 [...], theta0, delta, dirn, range); fb2 shares fb1's f"""
    x = np.asarray(x, float)
    x1, x2 = x[:7].copy(), x[7:14].copy()
    x2[0] = x1[0]
    return x1, x2, x[14], x[15], (1. if x[16] >= 0 else -1.), x[17]


def solve_fourbar(xk, thetas):
    """joint positions A, B and press point P (N x 2) and transmission angle mu for crank angles `thetas`"""
    f, a, b, c, p, beta, sigma = xk
    sigma = 1. if sigma >= 0 else -1.
    o2 = np.array([0., f])
    A = np.stack([a * np.cos(thetas), a * np.sin(thetas)], 1)
    v = o2 - A; d = np.linalg.norm(v, axis=1)
    l = (b * b - c * c + d * d) / (2 * d); h2 = b * b - l * l
    if np.any(h2 < 0):
        raise ValueError('linkage cannot be assembled over the whole sweep')
    u = v / d[:, None]; n = np.stack([-u[:, 1], u[:, 0]], 1)
    B = A + l[:, None] * u + sigma * np.sqrt(h2)[:, None] * n
    phi = np.arctan2(B[:, 1] - f, B[:, 0])
    P = o2 + p * np.stack([np.cos(phi + beta), np.sin(phi + beta)], 1)
    mu = np.arccos(np.clip((b * b + c * c - d * d) / (2 * b * c), -1, 1))
    return dict(O2=o2, A=A, B=B, P=P, mu=mu)


def sweep(x, n=181):
    x1, x2, theta0, delta, dirn, rng = split(x)
    th = theta0 + dirn * np.linspace(0, rng, n)
    return th, solve_fourbar(x1, th), solve_fourbar(x2, th + delta)


def main():
    x = np.load(os.path.join(HERE, 'dimensions.npy'))[:18]
    x1, x2, theta0, delta, dirn, rng = split(x)
    th, s1, s2 = sweep(x)
    out = {'units': 'mm, deg', 'motor': {'theta0': round(float(np.degrees(theta0)), 3), 'range': round(float(np.degrees(rng)), 3),
                                         'direction': 'CCW' if dirn > 0 else 'CW',
                                         'fb2_offset_delta': round(float(np.degrees(delta)), 3)}}
    for name, xk, s in (('fb1', x1, s1), ('fb2', x2, s2)):
        d = {k: round(float(v), 3) for k, v in zip(NAMES, xk)}
        d['beta'] = round(float(np.degrees(xk[5])), 3); d['sigma'] = 1 if xk[6] >= 0 else -1
        P = s['P']
        d['press_point_start'] = P[0].round(2).tolist(); d['press_point_end'] = P[-1].round(2).tolist()
        d['transmission_angle_range'] = np.degrees([s['mu'].min(), s['mu'].max()]).round(1).tolist()
        out[name] = d
        print(f'{name}: f {d["f"]:.2f}  a {d["a"]:.2f}  b {d["b"]:.2f}  c {d["c"]:.2f}  p {d["p"]:.2f} mm  '
              f'beta {d["beta"]:.2f} deg  branch {d["sigma"]:+d}')
        print(f'      P {P[0].round(2)} -> {P[-1].round(2)} (y stroke {P[-1, 1] - P[0, 1]:+.2f} mm), '
              f'mu {d["transmission_angle_range"]} deg')
    m = out['motor']
    print(f'motor: from {m["theta0"]:.2f} deg, {m["range"]:.2f} deg {m["direction"]}; FB2 crank at '
          f'{m["fb2_offset_delta"]:+.2f} deg from FB1')
    with open(os.path.join(HERE, 'dimensions.json'), 'w') as fh:
        json.dump(out, fh, indent=2)
    print('->', os.path.join(HERE, 'dimensions.json'))

    try:
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(6, 6))
    for s, col, lab in ((s1, 'tab:blue', 'FB1 (plunger)'), (s2, 'tab:orange', 'FB2 (tip ejector)')):
        ax.plot(*s['P'].T, color=col, lw=2, label=f'{lab}: press point')
        for i in (0, len(th) // 2, -1):
            pts = np.array([[0, 0], s['A'][i], s['B'][i], s['O2']])
            ax.plot(*pts.T, '-o', color=col, alpha=0.35 + 0.3 * (i == 0), ms=3)
            ax.plot(*np.array([s['B'][i], s['P'][i], s['O2']]).T, '-', color=col, alpha=0.35)
    ax.axvline(30, color='k', lw=0.6, ls='--')
    ax.set_aspect('equal'); ax.set_xlabel('x (mm)'); ax.set_ylabel('y (mm)'); ax.legend(loc='lower right')
    ax.set_title('Start, middle and end of the motor sweep')
    plt.show()


if __name__ == '__main__':
    main()
