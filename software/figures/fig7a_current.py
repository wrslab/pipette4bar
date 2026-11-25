"""Fig. 7(a): motor current while FB1 presses the plunger through both stages (three runs on the prototype).

Logs (data/stall_log_*.csv): FB1 pressed at a 2 A current cap from the neutral position (1993 units; 1 unit = 360/4096
deg); only the pressing part of each run (position still rising) is plotted. Panels (b) and (c) of Fig. 7 are photos
and video frames and are not reproduced here.
usage (from figures/): python fig7a_current.py   -> out/fig7a_current.pdf/.png
"""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import paper_style as S

S.use()
HERE = Path(__file__).resolve().parent
RUNS = ['stall_log_20261124_190331.csv', 'stall_log_20261124_190503.csv', 'stall_log_20261124_190519.csv']
NEUTRAL = 1993
fig = plt.figure(figsize=(S.W_IN, 3.2))
ax = fig.add_axes([0.14, 0.2, 0.8, 0.75])
allx, ally = [], []
for f, m in zip(RUNS, ('o', 's', '^')):
    r = list(csv.DictReader(open(HERE / 'data' / f)))
    p = np.array([float(x['pos']) for x in r]); c = np.array([float(x['current_mA']) for x in r]) / 1000
    k = int(np.argmax(p)) + 1                                    # pressing part, up to the deepest point
    p, c = p[:k], c[:k]
    keep = np.r_[True, np.diff(p) > 0]                           # drop samples while the motor stands still
    a = (p[keep] - NEUTRAL) * 360 / 4096
    ax.plot(a, c[keep], m, ms=3, mfc='none', mew=1.0, color='0.35', lw=0)
    allx += list(a); ally += list(c[keep])
allx, ally = np.array(allx), np.array(ally)
s1 = (allx > 10) & (allx < 27); s2 = allx > 31
print(f'stage 1 mean {ally[s1].mean():.2f} A (sd {ally[s1].std():.2f}), stage 2 at 35..38 deg '
      f'{ally[(allx > 35) & (allx < 38)].mean():.2f} A, end {ally.max():.2f} A at {allx[np.argmax(ally)]:.1f} deg')
ax.axvspan(29, 44, color='#1f4e9c', alpha=0.08, lw=0)
ax.axvline(29, color='#1f4e9c', lw=1.5, ls='--')
ax.text(28.0, 0.75, 'Stage 1', ha='right', color='0.3'); ax.text(30.5, 0.0, 'Stage 2', ha='left', va='bottom', color='#1f4e9c')
ax.set_xlabel('Motor angle (deg)'); ax.set_ylabel('Current (A)')
ax.set_xlim(0, 44); ax.set_ylim(-0.1, 2.1); ax.set_xticks([0, 20, 40]); ax.grid(color='0.9')
ax.spines[['top', 'right']].set_visible(False)
S.save(fig, str(HERE / 'out' / 'fig7a_current'))
