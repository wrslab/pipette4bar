"""Paper figure: FB1 press tip of the final design (R16 nose + L = 30 envelope), seed 18.

(a) rocker tip and plunger dome at first touch, at the junction of the two faces, and fully pressed
(b) horizontal offset of the contact point from the button axis, (c) motor torque at 50 N, over the motor angle
input: case json written by envelope/gen_case.py (adopted design, L 30, rho 16)
usage (from figures/): python plot_paper_tip.py ../envelope/case18.json   -> out/press_tip_curves.pdf/.png  (Fig. 3)
"""
import sys, json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle

import paper_style as S
S.use()
FS = S.FS
OUT = Path(__file__).resolve().parent / 'out' / 'press_tip_curves'
c = json.load(open(sys.argv[1]))
th, on, st = np.array(c['th']), np.array(c['on']) > 0, np.array(c['stage'])
phi, ytop, Q, T = np.array(c['phi']), np.array(c['ytop']), np.array(c['Q']), np.array(c['T'])   # case json is at the 50 N design load
O2 = np.array(c['link']['O2']); f = c['link']['f']
body = np.array(c['body']); face1, face2 = np.array(c['face']), np.array(c['face2'])
R_BTN, X_BTN = 25., -30.
rot = lambda a: np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
world = lambda q, k: O2 + np.asarray(q) @ rot(phi[k]).T
LW = 1.5                                    # pt: every line of the figure
BLUE, ORANGE, GREY = '#1f4e9c', '#d9822b', '0.55'

k_touch = int(np.argmax(on)); k_junc = int(np.argmax(st == 2)); k_end = len(th) - 1
# one row: (a) the drawing, then (b) and (c) side by side, narrow
fig = plt.figure(figsize=(S.W_IN, 2.5))
YA, HA = 0.30, 0.67                             # bottom and height of the two plots
ax = fig.add_axes([0.0, 0.005, 0.425, 0.99])          # the drawing takes the full height; (a) sits in its corner
# (a) world view: the button slides straight down the axis while the rocker turns about O2; drawn at many positions
# (button top = dome arc + short sides), with a line from O2 to the top of the dome at each position; the tip face
# (R16 nose, then the envelope) sweeps over these tops, so its length along the rocker shows the envelope's travel
K_REF = k_touch                                   # reference pose of the rocker: first touch
ks = np.unique(np.linspace(k_touch, k_end, 9).round().astype(int))
tb = np.radians(np.linspace(68, 112, 80))
for kk in ks:
    last = kk == k_end
    cy = ytop[kk] - R_BTN
    hw, y_e = R_BTN * np.cos(tb[0]), cy + R_BTN * np.sin(tb[0])
    cap = np.vstack([(X_BTN + hw, y_e - 3.0), np.c_[X_BTN + R_BTN * np.cos(tb), cy + R_BTN * np.sin(tb)],
                     (X_BTN - hw, y_e - 3.0)])
    ax.plot(*cap.T, color='black' if last else GREY, lw=LW if last else 1.0, alpha=1.0 if last else 0.8, zorder=1)
    col = BLUE if st[kk] == 2 else ORANGE
    q = np.asarray(Q[kk])                                   # contact point (the dome top in stage 2)
    ax.plot([O2[0], q[0]], [O2[1], q[1]], color=GREY, lw=1.0, ls='--', zorder=1)          # O2 -> contact
    ax.plot(*q, 'o', ms=3.4, color=col, zorder=5)
    # the same point carried with the rocker to full press: an arc about O2 that ends on the tip face
    a0 = np.arctan2(*(q - O2)[::-1]); da = phi[K_REF] - phi[kk]     # turned back by the rocker's own rotation
    r = np.linalg.norm(q - O2); aa = a0 + np.linspace(0, da, 30)
    ax.plot(O2[0] + r * np.cos(aa), O2[1] + r * np.sin(aa), color=col, lw=1.0, ls=':', zorder=2)
fw1, fw2 = world(face1, K_REF), world(face2, K_REF)                  # tip face drawn at the first-touch pose
mid = world(face1[len(face1) // 2], K_REF)
ax.plot(*np.c_[O2, mid], color='black', lw=LW, solid_joinstyle='round')
ax.plot(*fw1.T, color=ORANGE, lw=LW * 1.6, zorder=4, label='R16 nose')
ax.plot(*fw2.T, color=BLUE, lw=LW * 1.6, zorder=4, label='Envelope')
ax.axvline(X_BTN, color='black', lw=LW, ls=(0, (8, 2, 1.5, 2)), zorder=0)
ax.plot(*O2, 'o', ms=4, color='black'); ax.text(O2[0] - 1.0, O2[1] + 1.5, '$O_2$', ha='left', va='bottom')
# drawn mirrored (x axis reversed) like the built end-effector: in the paper's frame x = -x_model
ax.set_anchor('C'); ax.set_aspect('equal'); ax.set_xlim(3, -42); ax.set_ylim(45.2, 83); ax.axis('off')
ax.legend(loc='lower left', fontsize=FS, frameon=False, handlelength=0, handletextpad=0, labelcolor='linecolor',
          borderaxespad=0, bbox_to_anchor=(0.0, 0.02), labelspacing=0.25)      # coloured words, no line samples

shade = lambda a_: (a_.axvspan(th[k_touch], th[k_junc], color=ORANGE, alpha=0.10, lw=0),
                    a_.axvspan(th[k_junc], th[k_end], color=BLUE, alpha=0.10, lw=0))
b1 = fig.add_axes([0.53, YA, 0.18, HA]); shade(b1)
b1.plot(th[on], -(Q[on, 0] - X_BTN), color='black', lw=LW)          # offset in the paper's (mirrored) frame
b1.axhline(0, color='0.6', lw=LW)
b1.set_ylabel('Offset (mm)', labelpad=2); b1.set_xlabel('Angle (deg)')
b1.set_ylim(-6.5, 2.4); b1.set_yticks([-6, -3, 0])     # headroom for the letter
b2 = fig.add_axes([0.81, YA, 0.18, HA]); shade(b2)
b2.plot(th[on], T[on], color='black', lw=LW)
b2.axhline(3.0, color='#c0392b', lw=LW, ls='--')
b2.set_ylabel('Torque (N·m)', labelpad=2); b2.set_xlabel('Angle (deg)')
b2.set_ylim(0, 4.3); b2.set_yticks([0, 1, 2, 3, 4])     # headroom for the panel letter above the limit line
for a_ in (b1, b2):
    a_.set_xlim(th[k_touch] - 1, th[k_end] + 0.5)
    a_.spines[['top', 'right']].set_visible(False); a_.grid(color='0.9', lw=0.6)
    a_.set_xticks([30, 50])
fig.text(0.01, YA + 0.95 * HA, '(a)', ha='left', va='top', fontsize=FS)      # top-left corner of (a)      # the three letters on one line
b1.text(0.95, 0.95, '(b)', transform=b1.transAxes, ha='right', va='top', fontsize=FS)
b2.text(0.95, 0.95, '(c)', transform=b2.transAxes, ha='right', va='top', fontsize=FS)
S.save(fig, str(OUT))
print('touch %.2f junction %.2f end %.2f; offset max %.2f; T stage2 %.2f..%.2f' % (
    th[k_touch], th[k_junc], th[k_end], (Q[on, 0] - X_BTN).max(), T[st == 2].min(), T[st == 2].max()))
