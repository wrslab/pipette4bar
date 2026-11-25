"""Fig. 4 (out/fig_optimum): (a) lower bound of the first step over the frame length f, (b), (c) the optimal
dimensions drawn on FB1 and FB2. Also writes out/fig_constraints and out/fig_linkage (symbols of the first step and
the dimensions on the linkage; not in the paper).
Labels are typeset by LaTeX (matplotlib usetex; needs a LaTeX installation with the times package).
usage (from figures/): python fig_linkage.py
"""
import sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, Arc

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / 'optimization')]
import four_bar_opt as F
F.JOINT_X_RANGE = (-12.5, 25.)
F.CRANK_ANG_MAX = np.radians(80.)
import opt_slsqp_refine as R
import paper_style as S
import latex_labels as L

FS = S.FS
L.use_latex(FS)
BLUE, RED, GREY = '#1f4e9c', '#c0392b', '0.35'
IMGS = HERE / 'out'
x_fin = np.load(HERE.parent / 'optimization' / 'results' / 'four_bar_result_x25_c80_lo-12.5_seed18_T3.npy')
W = (F.FB1_WORK, F.FB2_WORK)
H_FREE = 3.0                         # free zone h of the first step (mm)
W_IN = S.W_IN
sols = F.solve_dual(x_fin, 721)
parts = F.split(x_fin)               # (x1, x2, theta0, delta, dirn, motor_range), x_k = (f, a, b, c, p, beta, sigma)


def dim(ax, p, q, color='black', lw=1.5, style='<->'):
    ax.annotate('', p, q, arrowprops=dict(arrowstyle=style, lw=lw, color=color, shrinkA=0, shrinkB=0,
                                          mutation_scale=10), zorder=7)


def leader(ax, tip, start, color='black'):
    ax.annotate('', tip, start, arrowprops=dict(arrowstyle='-|>', lw=1.5, color=color, shrinkA=0, shrinkB=0,
                                                mutation_scale=9), zorder=7)


def angle_arc(ax, c, v1, v2, r, color):
    """arc of radius r at c from direction v1 to v2 (the smaller angle); returns the bisector direction"""
    a1, a2 = np.degrees(np.arctan2(v1[1], v1[0])), np.degrees(np.arctan2(v2[1], v2[0]))
    d = (a2 - a1 + 180) % 360 - 180
    lo, hi = (a1, a1 + d) if d > 0 else (a1 + d, a1)
    ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=lo, theta2=hi, color=color, lw=1.5, zorder=6))
    m = np.radians((lo + hi) / 2)
    return np.array([np.cos(m), np.sin(m)])


def base(ax, k, end_alpha=0.55, y_line=(-27, 100), half=False):
    """linkage k (0: FB1, 1: FB2) at the start (solid) and the end (dashed) of the motor stroke, press-point path with
    the working stroke thick, joint band, keep-out circle and button line; returns (sol, colour, error sample index)"""
    sol, col, w = sols[k], (BLUE, RED)[k], W[k]
    O2, P = sol['O2'], sol['P']
    if half:                                               # only the upper half of the keep-out circle
        ax.add_patch(Arc((0, 0), 2 * F.R_CLEAR, 2 * F.R_CLEAR, theta1=0, theta2=180, ec='0.6', ls=':', lw=1.5))
    else:
        ax.add_patch(Circle((0, 0), F.R_CLEAR, fc='none', ec='0.6', ls=':', lw=1.5))
    ax.axvspan(*F.JOINT_X_RANGE, color='0.93', zorder=0, lw=0)
    ax.plot([-30, -30], y_line, color='black', lw=1.5, ls='-.', zorder=0)
    ax.plot(P[:, 0], P[:, 1], color=col, lw=1.5, zorder=1)
    mm = F.work_mask(P, w)
    ax.plot(P[mm, 0], P[mm, 1], color=col, lw=5.0, alpha=0.35, zorder=1)      # highlight band of the working stroke
    for j, ls, lw, a in ((-1, '--', 1.5, end_alpha), (0, '-', 1.5, 1.0)):
        A, B, Pj = sol['A'][j], sol['B'][j], P[j]
        ax.plot(*np.c_[(0, 0), A, B], color=col, lw=lw, ls=ls, alpha=a, zorder=3, solid_joinstyle='round',
                dash_joinstyle='round')
        ax.add_patch(Polygon([O2, B, Pj], closed=True, fc='none', ec=col, lw=lw, ls=ls, alpha=a, zorder=3,
                             joinstyle='round'))
        for q in (A, B):
            ax.add_patch(Circle(q, 1.0, fc='white', ec=col, lw=1.5, alpha=a, zorder=4))
        ax.add_patch(Circle(Pj, 1.2, fc=col, ec='none', alpha=a, zorder=4))
    for q in ((0, 0), O2):
        ax.add_patch(Circle(q, 1.3, fc='black', zorder=5))
    i = np.where(mm)[0][np.argmax(np.abs(P[mm, 0] + 30))]       # largest deviation inside the working stroke
    ax.plot([-30, P[i, 0]], [P[i, 1], P[i, 1]], color='black', lw=1.5, zorder=6, solid_capstyle='butt')
    return sol, col, i


def finish(fig, axs, name, h_in, labels, xl, yl):
    for ax in axs:
        ax.set_aspect('equal'); ax.set_xlim(*xl); ax.set_ylim(*yl); ax.axis('off')
    IMGS.mkdir(exist_ok=True)
    for ext in ('pdf', 'png'):
        fig.savefig(IMGS / f'{name}.{ext}', dpi=300, facecolor='white')
    print(name, f'{W_IN * 25.4:.1f} x {h_in * 25.4:.1f} mm, {len(labels)} labels')
    plt.close(fig)


# =============================================================== 1. symbols of the first step
H1 = 5.9
fig, axs = plt.subplots(1, 2, figsize=(W_IN, H1))
fig.subplots_adjust(left=0, right=1, bottom=0, top=0.93, wspace=0.0)
lab = L.Labels(FS)
for k, (ax, name) in enumerate(zip(axs, ('FB1 (plunger)', 'FB2 (ejector)'))):
    sol, col, i = base(ax, k)
    O2, P, A0, B0, w, kk = sol['O2'], sol['P'], sol['A'][0], sol['B'][0], W[k], k + 1
    xw = -38.5                                             # working stroke W_k, on the left of the button line
    dim(ax, (xw, min(w)), (xw, max(w)), color=col)
    for yv in w:
        ax.plot([xw - 1.5, -30], [yv, yv], color=col, lw=1.5, zorder=2)
    lab(ax, xw - 1.5, np.mean(w), rf'$W_{kk}$', ha='right', color=col)
    u = angle_arc(ax, B0, A0 - B0, O2 - B0, 7.5, col)      # transmission angle at B (solid pose)
    if k == 0:
        lab(ax, 3.0, -3.5, r'$O_1$', ha='left', va='top')
        lab(ax, 3.0, O2[1] + 1.0, r'$O_2$', ha='left', va='bottom')
        lab(ax, P[0, 0] - 2.5, P[0, 1], r'$y_1^{\mathrm{s}}$', ha='right')
        lab(ax, P[-1, 0] + 3.0, P[-1, 1] - 5.5, r'$y_1^{\mathrm{e}}$', ha='left')
        lab(ax, -34.0, 88.0, r'$E_1$', ha='right', va='bottom'); leader(ax, (-29.6, P[i, 1] + 0.8), (-34.0, 88.5))
        lab(ax, 5.0, 54.0, r'$\mu_1$', ha='left', color=col); leader(ax, B0 + 7.5 * u, (5.0, 55.0), color=col)
        for xv, s in zip(F.JOINT_X_RANGE, (r'$x_{\min}$', r'$x_{\max}$')):
            lab(ax, xv, -28.5, s, va='top')
        lab(ax, -30, -28.5, r'$x\!=\!-30$', va='top', ha='right')
        A2 = sols[1]['A'][0]                               # distance of the two crank pins
        ax.add_patch(Circle(A2, 1.0, fc='white', ec=RED, lw=1.5, zorder=4))
        ax.plot([0, A2[0]], [0, A2[1]], color=RED, lw=1.5, alpha=0.5, zorder=2)
        dim(ax, A0, A2)
        lab(ax, A2[0] + 1.5, A2[1] + 6.0, r'$d_A$', ha='left')
    else:
        lab(ax, -3.0, -3.5, r'$O_1$', ha='right', va='top')
        lab(ax, 2.0, O2[1] - 4.5, r'$O_2$', ha='center', va='top')
        lab(ax, P[0, 0] + 1.5, P[0, 1] - 2.0, r'$y_2^{\mathrm{s}}$', ha='left', va='top')
        lab(ax, P[-1, 0] - 1.0, P[-1, 1] + 2.5, r'$y_2^{\mathrm{e}}$', ha='center', va='bottom')
        lab(ax, -22.0, 58.0, r'$E_2$', ha='left', va='bottom'); leader(ax, (-27.8, P[i, 1] + 0.5), (-21.5, 58.5))
        lab(ax, 17.5, 86.0, r'$\mu_2$', ha='left', va='bottom', color=col)
        leader(ax, B0 + 7.5 * u, (18.0, 86.5), color=col)
        dim(ax, (xw, max(w)), (xw, max(w) + H_FREE), style='-')        # free zone h above the working stroke
        ax.plot([xw - 1.5, -30], [max(w) + H_FREE] * 2, color='black', lw=1.5, zorder=2)
        lab(ax, xw - 1.5, max(w) + H_FREE + 2.5, r'$h$', ha='right')
        e = np.array([np.cos(np.radians(-65)), np.sin(np.radians(-65))])   # keep-out radius
        dim(ax, (0, 0), F.R_CLEAR * e, style='->', color=GREY)
        lab(ax, *(11.0 * e + (2.0, 0.0)), r'$r_{\mathrm{m}}$', ha='left', color=GREY)
        g = F.CRANK_ANG_MAX                                               # largest crank angle
        ax.plot([0, 29], [0, 0], color=GREY, lw=1.5, zorder=2)
        ax.plot([0, 27 * np.cos(g)], [0, 27 * np.sin(g)], color=GREY, lw=1.5, ls='--', zorder=2)
        ax.add_patch(Arc((0, 0), 15, 15, theta1=0, theta2=np.degrees(g), color=GREY, lw=1.5, zorder=6))
        lab(ax, 8.5, 4.6, r'$\gamma_{\max}$', ha='left', color=GREY)
    lab.title(ax, name, col)
finish(fig, axs, 'fig_constraints', H1, lab.items, (-52, 32), (-36, 102))

# =============================================================== 2. result: dimensions on the linkage
H2 = 5.75
fig, axs = plt.subplots(1, 2, figsize=(W_IN, H2))
fig.subplots_adjust(left=0, right=1, bottom=0.13, top=0.935, wspace=0.0)
lab = L.Labels(FS)
theta0, delta, dirn, rng = parts[2], parts[3], parts[4], parts[5]
E = R.straightness_cont(x_fin)
# symbols in math (Computer Modern), numbers as text (Times), so the digits match the tick labels of the other figures
num = lambda v, n=2: (r'$-$' if v < 0 else '') + f'{abs(v):.{n}f}'
val = lambda s, v, n=2: rf'${s}\!=\,$' + num(v, n)
deg = lambda s, v, n=2: rf'${s}\!=\,$' + num(v, n) + r'$^\circ$'
box = None                                   # no white box: the text glow replaces it
YB = -10.5                                                  # first text line below the drawings
for k, (ax, name) in enumerate(zip(axs, ('FB1 (plunger)', 'FB2 (ejector)'))):
    sol, col, i = base(ax, k, end_alpha=0.35, y_line=(-3, 89 if k == 0 else 100), half=True)
    f, a, b, c, p, beta, sig = parts[k][:7]
    O2, P, A0, B0, kk = sol['O2'], sol['P'], sol['A'][0], sol['B'][0], k + 1
    mu = np.degrees(sol['mu'])
    kw = dict(color=col, bbox=box)
    if k == 0:
        lab(ax, -3.0, 2.0, r'$O_1$', ha='right', va='bottom')
        lab(ax, 3.5, O2[1] - 1.0, r'$O_2$', ha='left', va='top')
        lab(ax, 5.5, 8.5, val('a_1', a), ha='left', **kw)
        lab(ax, 0.5, 40.0, val('b_1', b), ha='left', **kw)
        lab(ax, 3.0, 76.0, val('c_1', c), ha='left', **kw); leader(ax, (O2 + B0) / 2, (3.0, 75.0), color=col)
        lab(ax, -4.5, 88.5, val('p_1', p), ha='left', **kw)
        lab(ax, -55.0, 96.0, val('E_1', E[0]), ha='left')
        leader(ax, (-29.8, P[i, 1] + 0.8), (-36.0, 92.5))
    else:
        lab(ax, -3.0, 2.0, r'$O_1$', ha='right', va='bottom')
        lab(ax, 2.0, O2[1] - 4.5, r'$O_2$', ha='center', va='top')
        lab(ax, 0.5, 16.5, val('a_2', a), ha='right', **kw)
        lab(ax, 11.0, 30.0, val('b_2', b), ha='right', **kw)
        lab(ax, -14.0, 93.0, val('c_2', c), ha='left', **kw); leader(ax, (O2 + B0) / 2, (2.0, 90.0), color=col)
        lab(ax, -16.0, 42.0, val('p_2', p), ha='left', **kw)
        lab(ax, -55.0, 63.0, val('E_2', E[1]), ha='left', bbox=box)
        leader(ax, (-31.5, P[i, 1] + 0.8), (-38.0, 59.5))
    lab(ax, -12.0, YB, deg(rf'\beta_{kk}', np.degrees(beta)) + r',\ ' + rf'$\sigma_{kk}\!=\!{"+" if sig >= 0 else "-"}$1',
        color=col)
    lab(ax, -12.0, YB - 9.0, rf'$\mu_{kk}\!=\,$' + num(mu.min(), 1) + r'$^\circ\!\sim$' + num(mu.max(), 1) + r'$^\circ$',
        color=col)
    lab.title(ax, name, col)
A1, A2 = sols[0]['A'][0], sols[1]['A'][0]
line1 = (val('f', parts[0][0]) + r',\ ' + val(r'|A_1A_2|', np.linalg.norm(A1 - A2)) + r'\quad{\mdseries (Unit: mm)}')
line2 = (deg(r'\theta_0', np.degrees(theta0), 1) + r',\ ' + deg(r'\delta', np.degrees(delta)) + r',\ '
         + deg(r'\Delta\theta', np.degrees(rng), 1) + (r' {\mdseries (CW)}' if dirn < 0 else r' {\mdseries (CCW)}'))
for yy, ln in ((0.072, line1), (0.012, line2)):
    lab.items.append(fig.text(0.5, yy, ln, ha='center', va='bottom', fontsize=FS))
finish(fig, axs, 'fig_linkage', H2, lab.items, (-56, 32), (-25, 102))

# =============================================================== 3. lower bound + result in one single-column figure
# (a) lower bound J*(f), drawn narrow and tall; (b), (c) optimal dimensions on FB1 and FB2
from scipy.optimize import minimize_scalar


def arc_err(f, p, w, n=2001):
    y = np.linspace(min(w), max(w), n)
    r2 = p * p - (y - f) ** 2
    return np.inf if r2.min() < 0 else np.max(np.abs(np.sqrt(r2) - 30))


def best_p(f, w):
    r = max(abs(min(w) - f), abs(max(w) - f))
    lo = max(30., r + 1e-6)
    if lo >= 50:
        return np.inf
    return minimize_scalar(lambda p: arc_err(f, p, w), bounds=(lo, 50.), method='bounded',
                           options=dict(xatol=1e-6)).fun


H3 = 4.85                                                   # in; was 5.55 (panels (b), (c) about 16% smaller)
BOT, TOP = 0.75 / H3, 1 - 0.36 / H3                         # vertical extent of the linkage panels (fixed margins in inches)
XL3, YL3 = (-41.5, 27.5), (-25, 104)                         # data range of the linkage panels (mm)
GAPBC = 0.0                                                 # gap between the panel boxes (the drawings keep a margin)
WA = 0.177                                                  # width of panel (a) (two thirds of the earlier 0.265)
_wp = (1 - (0.062 + WA + 0.023)) / 2                        # (b), (c) share the rest
_sc = (TOP - BOT) * H3 / (YL3[1] - YL3[0])                  # in per mm at equal aspect
_xw = _wp * W_IN / _sc                                      # data width that fills a panel
XL3 = (-7 - _xw / 2, -7 + _xw / 2)                          # widened about the old centre (-7 mm)
XA = 1 - 2 * _wp - GAPBC                                    # left edge of the linkage panels; (a) takes the rest
fig = plt.figure(figsize=(W_IN, H3))
wp = _wp
SHIFT_B = 0.035                                             # (b) moved right: less space between (b) and (c)
axs = [fig.add_axes([XA + k * (wp + GAPBC) + (SHIFT_B if k == 0 else 0), BOT, wp, TOP - BOT]) for k in (0, 1)]
lab = L.Labels(FS)
# Fig. 4 is drawn in the paper's frame, the mirror image of the model (x = -x_model, as the built end-effector): the
# linkage panels get a reversed x axis, labels keep their anchor but swap left/right alignment, and the signed values
# change: beta_k -> -beta_k, sigma_k -> -sigma_k, theta_0 -> 180 deg - theta_0, delta -> -delta, CW <-> CCW
SWAP = {'left': 'right', 'right': 'left'}
labm = lambda ax, x, y, s, **kw: lab(ax, x, y, s, **{**kw, 'ha': SWAP.get(kw.get('ha', 'center'), kw.get('ha', 'center'))})
line2m = (deg(r'\theta_0', 180 - np.degrees(theta0), 1) + r',\ ' + deg(r'\delta', -np.degrees(delta)) + r',\ '
          + deg(r'\Delta\theta', np.degrees(rng), 1) + (r' {\mdseries (CCW)}' if dirn < 0 else r' {\mdseries (CW)}'))
for k, (ax, name) in enumerate(zip(axs, ('(b) FB1 (plunger)', '(c) FB2 (ejector)'))):
    sol, col, i = base(ax, k, end_alpha=0.35, y_line=(-3, 86), half=True)
    f, a, b, c, p, beta, sig = parts[k][:7]
    O2, P, A0, B0, kk = sol['O2'], sol['P'], sol['A'][0], sol['B'][0], k + 1
    mu = np.degrees(sol['mu'])
    kw = dict(color=col, bbox=box)
    if k == 0:
        labm(ax, -3.0, 2.0, r'$O_1$', ha='right', va='bottom')
        labm(ax, 3.5, O2[1] - 1.0, r'$O_2$', ha='left', va='top')
        labm(ax, -4.5, 15.5, val('a_1', a), ha='right', **kw)        # mirrored: right of the crank, above O1
        labm(ax, 3.0, 40.0, val('b_1', b), ha='left', **kw)
        labm(ax, 4.0, 76.0, val('c_1', c), ha='left', **kw); leader(ax, (O2 + B0) / 2, (4.0, 75.0), color=col)
        labm(ax, -6.0, 88.5, val('p_1', p), ha='left', **kw)
        labm(ax, -45.0, 96.5, val('E_1', E[0]), ha='left', va='bottom')   # above the start of the path
        leader(ax, (-29.9, P[i, 1] + 0.8), (-34.0, 96.0))
    else:
        labm(ax, -3.0, 2.0, r'$O_1$', ha='right', va='bottom')
        labm(ax, 2.0, O2[1] - 4.5, r'$O_2$', ha='center', va='top')
        labm(ax, -3.5, 16.5, val('a_2', a), ha='right', **kw)
        labm(ax, 9.0, 30.0, val('b_2', b), ha='right', **kw)
        labm(ax, 4.0, 86.0, val('c_2', c), ha='left', **kw); leader(ax, (O2 + B0) / 2, (10.0, 83.0), color=col)
        labm(ax, -16.0, 42.0, val('p_2', p), ha='left', **kw)
        labm(ax, -45.0, 96.0, val('E_2', E[1]), ha='left', bbox=box)
        leader(ax, (-31.2, P[i, 1] + 0.9), (-35.0, 92.5))
    labm(ax, -7.0, YB, deg(rf'\beta_{kk}', -np.degrees(beta)) + r',\ ' + rf'$\sigma_{kk}\!=\!{"-" if sig >= 0 else "+"}$1',
        color=col)
    labm(ax, -7.0, YB - 9.0, rf'$\mu_{kk}\!=\,$' + num(mu.min(), 1) + r'$^\circ\!\sim$' + num(mu.max(), 1) + r'$^\circ$',
        color=col)
    lab.title(ax, name, col)
    ax.set_aspect('equal'); ax.set_xlim(*XL3[::-1]); ax.set_ylim(*YL3); ax.axis('off')
for yy, ln in ((0.40 / H3, line1), (0.067 / H3, line2m)):
    lab.items.append(fig.text(XA + wp + GAPBC / 2, yy, ln, ha='center', va='bottom', fontsize=FS))

# (a) lower bound over the shared frame length
YA0 = BOT + (-3 - YL3[0]) / (YL3[1] - YL3[0]) * (TOP - BOT)   # bottom of the linkage drawings (y = -3 mm)
axb = fig.add_axes([0.062, YA0, WA, TOP - YA0])      # (a) as tall as the drawings of (b), (c)   # wide: the quantity is in the title, not on the axis
fs = np.linspace(40, 85, 181)
Eb = np.array([[best_p(f, w) for w in W] for f in fs])
tot = Eb.sum(1) + F.W_F * fs
ib = int(np.nanargmin(tot))
fb = minimize_scalar(lambda f: sum(best_p(f, w) for w in W) + F.W_F * f, bounds=(fs[ib - 2], fs[ib + 2]),
                     method='bounded', options=dict(xatol=1e-4))
axb.plot(fs, Eb[:, 0], color=BLUE, lw=1.5); axb.plot(fs, Eb[:, 1], color=RED, lw=1.5); axb.plot(fs, tot, color='black', lw=1.5)
axb.plot(fb.x, fb.fun, 'o', color='black', ms=7, zorder=5)
axb.set_xlim(40, 85); axb.set_ylim(0, 14); axb.set_xticks([40, 60, 80]); axb.set_yticks([0, 4, 8, 12])
axb.grid(color='0.88', lw=0.8); axb.spines[['top', 'right']].set_visible(False)
axb.tick_params(labelsize=FS)
lab.items += [axb.set_xlabel(r'$f$ (mm)', fontsize=FS)]
lab.items.append(axb.set_title('(a) Error (mm)', fontsize=FS, pad=4))
for s_, xy, col in ((r'$E_1$', (41.5, 2.2), BLUE), (r'$E_2$', (74.0, 0.2), RED), (r'$J^\ast$', (61.0, 9.8), 'black')):
    lab.items.append(axb.text(*xy, s_, color=col, fontsize=FS, ha='left', va='bottom'))
print('bound', round(fb.x, 2), round(fb.fun, 3))

IMGS.mkdir(exist_ok=True)
S.glow_all(fig)                             # all text glows (house rule)
S.write_png_pdf(fig, str(IMGS / 'fig_optimum'))
print('fig_optimum', f'{W_IN * 25.4:.1f} x {H3 * 25.4:.1f} mm, {len(lab.items)} labels')
plt.close(fig)
