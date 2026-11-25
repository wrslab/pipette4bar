"""Results figures: (1) with vs without joint-force optimisation, (2) trajectory tolerance 0.1 / 0.5 / 1.0 mm.

Ball-tip model of the optimisation (tip radius 3 mm at P1), 50 N vertical on the FB1 press point, plotted against the
plunger depth over the FB1 working stroke (0 = first contact, 25 = fully pressed).
  without force optimisation : step-1 optimum of the adopted branch (seed 18, SLSQP)
  with force optimisation    : adopted design (optimization/results/four_bar_result_x25_c80_lo-12.5_seed18_T3.npy)
  tolerance 0.5 / 1.0        : optimization/run_tol_sweep.py -> results/four_bar_result_tol{0.5,1}.npy
usage (from figures/): python plot_results_compare.py   -> out/res_forceopt (Fig. 5), out/res_tolerance (Fig. 6)
"""
import sys, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F
F.JOINT_X_RANGE = (-12.5, 25.)
F.CRANK_ANG_MAX = np.radians(80.)
import paper_style as S

S.use()
HERE = Path(__file__).resolve().parent
OUT = HERE / 'out'
RES = Path(__file__).resolve().parents[1] / 'optimization' / 'results'
FP, R_BTN, R_TIP = 50., 25., 3.
cr = lambda a, b: a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


def loads(x, n=4001):
    x1, _, th0, _, d, rng = F.split(x)
    s = F.solve_fourbar(x1, F.motor_angles(th0, d, rng, n))
    A, B, P, O2 = s['A'], s['B'], s['P'], s['O2']
    m = (P[:, 1] <= max(F.FB1_WORK)) & (P[:, 1] >= min(F.FB1_WORK))
    u = (B - A) / np.linalg.norm(B - A, axis=1)[:, None]
    Fv = np.array([0., FP])
    N = cr(P - O2, Fv) / cr(B - O2, u)
    RO2 = np.linalg.norm(Fv - N[:, None] * u, axis=1)
    T = np.abs(cr(A, N[:, None] * u)) / 1000
    depth = max(F.FB1_WORK) - P[:, 1]
    dev = P[:, 0] - F.X_LINE
    o = np.argsort(depth[m])
    return {k: v[m][o] for k, v in dict(depth=depth, N=N, RO2=RO2, T=T, dev=dev).items()}


def straight(x):
    s1, s2 = F.solve_dual(x, 20001)
    out = []
    for s, w in ((s1, F.FB1_WORK), (s2, F.FB2_WORK)):
        P = s['P']; m = (P[:, 1] >= min(w)) & (P[:, 1] <= max(w))
        out.append(np.abs(P[m, 0] - F.X_LINE).max())
    return out


rows = {json.loads(l)['seed']: json.loads(l) for l in open(RES / 'twostep_x25_c80_lo-12.5_buf4.5_step1.jsonl')}
x_wo = np.array(rows[18]['x_slsqp'])
x_w = np.load(RES / 'four_bar_result_x25_c80_lo-12.5_seed18_T3.npy')[:18]
x_t = {0.1: x_w, 0.5: np.load(RES / 'four_bar_result_tol0.5.npy'), 1.0: np.load(RES / 'four_bar_result_tol1.npy')}

GREY, BLUE, RED, GREEN = '0.55', '#1f4e9c', '#c0392b', '#2e8b57'


def panel_label(fig, ax, t, dy=0.30):
    ax.text(0.5, -dy, t, transform=ax.transAxes, ha='center', va='top', fontsize=S.FS)


# ---------------------------------------------------------------- 1. force optimisation on / off
fig, axs = plt.subplots(1, 2, figsize=(S.W_IN, 3.5))
fig.subplots_adjust(left=0.12, right=0.99, top=0.84, bottom=0.21, wspace=0.42)
for x, col, ls, lab in ((x_wo, GREY, '--', 'Without'), (x_w, BLUE, '-', 'With')):
    r = loads(x)
    axs[0].plot(r['depth'], np.abs(r['N']), color=col, ls=ls, lw=1.5, label=lab)
    axs[0].plot(r['depth'], r['RO2'], color=col, ls=ls, lw=1.5)
    axs[1].plot(r['depth'], r['T'], color=col, ls=ls, lw=1.5)
    print(f'{lab:8s}: |F_AB| max {np.abs(r["N"]).max():.1f} N, R_O2 max {r["RO2"].max():.1f} N, '
          f'T {r["T"].min():.2f}..{r["T"].max():.2f} N m, straightness {straight(x)}')
axs[1].axhline(3.0, color=RED, lw=1.5, ls=':')
axs[1].text(0.5, 3.05, 'Limit', color=RED, va='bottom')
axs[0].set_ylabel('Pin force (N)'); axs[1].set_ylabel('Torque (N·m)')
for a in axs:
    a.set_xlabel('Depth (mm)'); a.set_xlim(0, 25); a.grid(color='0.9'); a.spines[['top', 'right']].set_visible(False)
axs[0].set_ylim(0, 200); axs[1].set_ylim(0, 4.6)
axs[0].text(1.0, 140, '$|N|$', ha='left', va='bottom', fontsize=S.FS)
axs[0].text(1.0, 58, '$R_{O_2}$', ha='left', va='top', fontsize=S.FS)
fig.legend(*axs[0].get_legend_handles_labels(), loc='upper center', ncol=2, frameon=False,
           title=None, bbox_to_anchor=(0.55, 1.0), handlelength=2.2)
for a, t in zip(axs, ('(a)', '(b)')):                    # panel letters inside the axes, no extra line below
    a.text(0.04, 0.04, t, transform=a.transAxes, ha='left', va='bottom', fontsize=S.FS)
S.save(fig, str(OUT / 'res_forceopt'))
plt.close(fig)

# ---------------------------------------------------------------- 2. tolerance 0.1 / 0.5 / 1.0
fig, axs = plt.subplots(1, 3, figsize=(S.W_IN, 2.75))
fig.subplots_adjust(left=0.105, right=0.985, top=0.80, bottom=0.27, wspace=0.78)
for (tol, x), col in zip(x_t.items(), (BLUE, GREEN, RED)):
    r = loads(x)
    off = -r['dev'] * R_BTN / (R_BTN + R_TIP)                # contact point on the dome (ball tip); sign in the
                                                             # paper's frame x = -x_model (mirror of the model)
    axs[0].plot(r['depth'], off, color=col, lw=1.5, label=f'{tol:g} mm')
    axs[1].plot(r['depth'], np.abs(r['N']), color=col, lw=1.5)
    axs[2].plot(r['depth'], r['T'], color=col, lw=1.5)
    s2 = r['depth'] >= 15
    print(f'tol {tol}: straightness {straight(x)}, contact offset stage 2 max {np.abs(off[s2]).max():.2f} mm '
          f'(dome angle {np.degrees(np.arcsin(np.abs(off[s2]).max() / R_BTN)):.1f} deg), '
          f'|F_AB| max {np.abs(r["N"]).max():.1f} N, R_O2 max {r["RO2"].max():.1f}, T max {r["T"].max():.2f}')
for a in axs:
    a.set_xlim(0, 25); a.set_xticks([0, 10, 20]); a.grid(color='0.9'); a.spines[['top', 'right']].set_visible(False)
    a.axvspan(15, 25, color='0.93', zorder=0, lw=0)
    a.set_xlabel('Depth (mm)')
axs[0].set_yticks([-2, -1, 0, 1]); axs[1].set_yticks([110, 120, 130]); axs[1].set_ylim(108, 130); axs[2].set_yticks([2.0, 2.5, 3.0])
axs[1].set_ylim(100, 130); axs[2].set_ylim(2.0, 3.2)
fig.legend(*axs[0].get_legend_handles_labels(), loc='upper center', ncol=3, frameon=False, bbox_to_anchor=(0.55, 1.0),
           handlelength=1.6, columnspacing=1.0)
for a, t, yl, pos in zip(axs, ('(a)', '(b)', '(c)'), ('Offset (mm)', 'Coupler (N)', 'Torque (N·m)'),
                         ((0.5, 0.04, 'bottom'), (0.5, 0.04, 'bottom'), (0.5, 0.04, 'bottom'))):
    a.set_ylabel(yl, labelpad=2)                             # quantity on the vertical axis, letter inside
    a.text(pos[0], pos[1], t, transform=a.transAxes, ha='center', va=pos[2], fontsize=S.FS)
S.save(fig, str(OUT / 'res_tolerance'))
plt.close(fig)
print('ok')
