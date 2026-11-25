"""Step 2 (joint-load optimisation) rerun with a looser straightness tolerance, for the tolerance comparison in Results.

Same setting as the final design (joints -12.5 <= x <= 25, crank <= 80 deg, free zone 4.5 mm in step 2, T <= 3.0 N m,
50 N on the FB1 press point); the step-1 reference straightness is the step-1 optimum. Starts: the DE results of the
two seeds that reach the branch (+1, -1, -1) (seeds 6 and 18).
usage: python -u run_tol_sweep.py 0.5 1.0      -> results/tol_sweep.jsonl, results/four_bar_result_tol{TOL}.npy
"""
import sys, json, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F
F.JOINT_X_RANGE = (-12.5, 25.)
F.CRANK_ANG_MAX = np.radians(80.)
import opt_slsqp_refine as R
import opt_force as O

HERE = Path(__file__).resolve().parent
rows = {json.loads(l)['seed']: json.loads(l) for l in open(HERE / 'results' / 'twostep_x25_c80_lo-12.5_buf4.5_step1.jsonl')}
ok = [r for r in rows.values() if r['slsqp_ok']]
O.E_REF = R.straightness_cont(np.array(min(ok, key=lambda r: r['cost_slsqp'])['x_slsqp']))
O.T_MAX = 3.0
F.BUFFER = 4.5
print('step-1 reference straightness', O.E_REF, flush=True)

with open(HERE / 'results' / 'tol_sweep.jsonl', 'a') as out:
    for tol in map(float, sys.argv[1:]):
        O.TOL = tol
        best = None
        for sd in (6, 18):
            x = np.array(rows[sd]['x']); t = time.time()
            for _ in range(6):
                x, res, viol = O.stage2(x)
                if viol < 1e-6:
                    break
            Nab, RO2, T = O.fb1_loads(x, 2001)
            e = R.straightness_cont(x)
            pin = float(max(np.abs(Nab).max(), RO2.max()))
            rec = dict(tol=tol, seed=sd, ok=bool(viol < 1e-4), viol=float(viol), pin=pin, AB=float(np.abs(Nab).max()),
                       O2=float(RO2.max()), T=float(T.max()), e=[float(v) for v in e], x=x.tolist())
            out.write(json.dumps(rec) + '\n'); out.flush()
            print(f'tol {tol}: seed {sd} pin {pin:.1f} N, T {T.max():.2f}, e {e[0]:.2f}/{e[1]:.2f}, '
                  f'viol {viol:.1e}, {time.time() - t:.0f} s', flush=True)
            if rec['ok'] and (best is None or (round(pin, 1), T.max()) < (round(best[0], 1), best[1])):
                best = (pin, T.max(), x)
        if best:
            np.save(HERE / 'results' / f'four_bar_result_tol{tol:g}.npy', best[2])
