"""Press tip of the adopted design: envelope face (stage 2) + circular nose (stage 1); the contact, offset and torque
over the motor stroke are written as a case json for figures/plot_paper_tip.py (Fig. 3).
usage (from envelope/):
    python gen_case.py case18.json ../optimization/results/four_bar_result_x25_c80_lo-12.5_seed18_T3.npy 30 16
(L = 30 mm per rad, nose radius rho = 16 mm). The resulting case18.json is included.
"""
import os, sys, json
os.environ.setdefault('JX_HI', '25')
from pathlib import Path
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import opt_joint2 as J
import four_bar_opt as F

HERE = Path(__file__).resolve().parent
# args: out.json [npy L rho1 label]; default = the joint optimum (L, rho1 stored in the npy)
v = np.load(sys.argv[2] if len(sys.argv) > 2 else
            HERE.parent / 'optimization' / 'results' / 'four_bar_result_x25_c80_lo-12.5_seed18_T3.npy')
x = v[:18]
L, rho1 = (float(sys.argv[3]), float(sys.argv[4])) if len(sys.argv) > 4 else (float(v[18]), float(v[19]))
LABEL = sys.argv[5] if len(sys.argv) > 5 else 'Joint opt. (x ≤ 25)'
N = 20001
e = J.evaluate(x, L, rho1, N)
s1, th, phi, psi, sg = e['s1'], e['th'], e['phi'], e['psi'], e['sg']
O2, f = s1['O2'], e['f']
R, XB, YR, YD = J.R_BTN, J.X_BTN, J.Y_REST, J.Y_DOWN
deg = np.degrees(np.abs(th - th[0]))
kt = int(np.ceil(e['k_touch']))
st2 = psi <= e['psi2']
on = np.arange(N) >= kt
stage = np.where(on, np.where(st2, 2, 1), 0)
y = np.where(st2, YD + L * psi, np.where(on, np.minimum(e['y1'], YR), YR))
# contact
C = np.stack([np.full(N, XB), y - R], 1)
I2 = np.array([O2[0] - sg * L, f])
n_s2 = (I2 - C) / np.linalg.norm(I2 - C, axis=1)[:, None]
Kw = O2 + np.einsum('nij,j->ni', np.stack([J.rot(p - phi[-1]) for p in phi]), e['Kref'])
n_s1 = (Kw - C) / np.linalg.norm(Kw - C, axis=1)[:, None]
n = np.where(st2[:, None], n_s2, n_s1)
Q = C + R * n
alpha = np.degrees(np.arctan2(n[:, 0], n[:, 1]))
dydpsi = np.gradient(y, psi)
I = np.stack([O2[0] - sg * dydpsi, np.full(N, f)], 1)
I[st2] = I2
CI = np.linalg.norm(I - C, axis=1)
dphidth = np.abs(np.gradient(phi, deg))
rate = np.where(on, np.abs(CI - R) * dphidth, 0.)
cum = np.concatenate([[0], np.cumsum(0.5 * (rate[1:] + rate[:-1]) * np.diff(deg))])
T = np.where(on, J.F_S2 * np.abs(np.gradient(y, th)) / 1000., 0.)
# faces in the reference frame (full press): R3 nose arc + envelope; page frame = rot(-phi_end) * ref
face = e['face']
arc, env = face[:15], face[15:]
pe = phi[-1]
to_page = lambda q: (J.rot(-pe) @ np.asarray(q).T).T
# schematic rocker body: O2-B and O2-nose stadiums + the material 3 mm behind the face
b_ref = J.rot(-(phi[-1] - phi[-1])) @ (s1['B'][-1] - O2)
nrm_env = np.array([J.rot(sg * p) @ nn for p, nn in zip(e['pg'], e['n2'])])
nrm_arc = (e['Kref'] - arc) / np.linalg.norm(e['Kref'] - arc, axis=1)[:, None]
back = np.vstack([arc + 3 * nrm_arc, env + 3 * nrm_env])
pad = Polygon(np.vstack([face, back[::-1]])).buffer(0)
body = unary_union([LineString([(0, 0), tuple(b_ref)]).buffer(4), Point(0, 0).buffer(4), Point(b_ref).buffer(4),
                    LineString([(0, 0), tuple(e['Kref'])]).buffer(3), pad]).buffer(0.5).buffer(-0.5)
if body.geom_type != 'Polygon':
    body = max(body.geoms, key=lambda g: g.area)
idx = np.unique(np.round(np.linspace(0, N - 1, 181)).astype(int))
r2 = lambda a: np.round(np.asarray(a), 3).tolist()
sl = lambda a: r2(np.asarray(a)[idx])
z2 = lambda a, m: r2(np.where(m[:, None], a, 0)[idx])
z1 = lambda a, m: r2(np.where(m, a, 0)[idx])
case = dict(
    kind='hybrid', label=LABEL, rho=rho1, dlabel=f'R{rho1:g} nose / env.',
    th=r2(deg[idx]), on=on[idx].astype(int).tolist(), stage=stage[idx].tolist(), phi=sl(phi), ytop=sl(y),
    Q=z2(Q, on), I=z2(I, on), alpha=z1(alpha, on), rate=sl(rate), cum=sl(cum), CI=z1(CI, on),
    K=z2(Kw, on & ~st2), T=sl(T),
    slip_total=round(float(cum[-1]), 2),
    alpha_min=round(float(alpha[on].min()), 1), alpha_max=round(float(alpha[on].max()), 1),
    face=r2(to_page(arc)), face2=r2(to_page(env[::2])), body=r2(to_page(np.array(body.exterior.coords))),
    link=dict(O1=[0, 0], O2=r2(O2), A=sl(s1['A']), B=sl(s1['B']), f=float(f)),
)
json.dump(case, open(sys.argv[1], 'w'))
print('first touch %.2f deg, stage 2 from %.2f, end %.2f; alpha %.1f..%.1f; stage-2 T %.2f..%.2f; slip %.2f'
      % (deg[kt], deg[np.argmax(st2)], deg[-1], case['alpha_min'], case['alpha_max'], T[st2].min(), T[st2].max(),
         case['slip_total']))
# self-check: contact point on the drawn face every frame
Fp = np.vstack([to_page(arc), to_page(env)])
d = [np.linalg.norm(O2 + Fp @ J.rot(phi[k]).T - Q[k], axis=1).min() for k in idx if on[k]]
print('max distance contact point -> drawn face %.3f mm over %d frames' % (max(d), len(d)))
