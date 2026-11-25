r"""The original two-step optimisation (ball tip at P), rerun with the joints allowed out to x = 25.

step 1  straightness: four_bar_opt DE (20 seeds) -> opt_slsqp_refine SLSQP on each -> best = stage-1 reference
step 2  force: opt_force.stage2 from each DE result, straightness <= stage-1 + 0.1 mm, min max FB1 pin force,
        torque limit T_MAX in (3.56 as before, 3.0 as now required)

usage (settings of the paper):
    JX_LO=-12.5 CRANK_MAX_DEG=80 BUF2=4.5 python -u run_twostep.py
  -> results/twostep_x25_c80_lo-12.5_buf4.5_step{1,2}.jsonl, results/four_bar_result_x25_c80_lo-12.5_buf4.5_slsqp.npy,
     results/four_bar_result_x25_c80_lo-12.5_buf4.5_force_T3.npy
  The adopted design is the step-2 result of seed 18, results/four_bar_result_x25_c80_lo-12.5_seed18_T3.npy.
"""
import os, sys, json, time
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'optimization'))
import four_bar_opt as F

JX_LO = float(os.environ.get('JX_LO', '-15'))            # lower x limit of the joints (button side)
F.JOINT_X_RANGE = (JX_LO, 25.)
CMAX = float(os.environ.get('CRANK_MAX_DEG', '90'))      # largest crank-pin angle from +x
F.CRANK_ANG_MAX = np.radians(CMAX)
BUF2 = float(os.environ.get('BUF2', '3'))                # ball-model buffer in step 2 (4.5 leaves room for the R16 nose)
TAG = ('' if CMAX == 90 else f'_c{CMAX:g}') + ('' if JX_LO == -15 else f'_lo{JX_LO:g}') + ('' if BUF2 == 3 else f'_buf{BUF2:g}')
import opt_slsqp_refine as R
import opt_force as O

HERE = Path(__file__).resolve().parent
J1, J2 = HERE / 'results' / f'twostep_x25{TAG}_step1.jsonl', HERE / 'results' / f'twostep_x25{TAG}_step2.jsonl'

if __name__ == '__main__':
    # ---- step 1a: DE, 20 seeds (resumable)
    done = {json.loads(l)['seed']: json.loads(l) for l in open(J1)} if J1.exists() else {}
    with open(J1, 'a') as out:
        for sd in range(20):
            if sd in done:
                continue
            t = time.time()
            res = F.optimize(seed=sd)
            x = res.x
            rec = dict(seed=sd, de_cost=float(res.fun), sec=round(time.time() - t), x=x.tolist())
            # ---- step 1b: SLSQP refine
            try:
                xr, rr, viol = R.refine(x)
                ok = bool(viol < 1e-6 and R.true_cost(xr) <= R.true_cost(x) + 1e-9)
            except Exception as e:
                ok, xr, viol = False, x, float('nan')
            rec.update(slsqp_ok=ok, viol=float(viol), x_slsqp=(xr if ok else x).tolist(),
                       cost_de=float(R.true_cost(x)), cost_slsqp=float(R.true_cost(xr)) if ok else None,
                       e_slsqp=[float(v) for v in R.straightness_cont(xr if ok else x)],
                       br=[int(np.sign(x[6])), int(np.sign(x[13]))], dirn=int(np.sign(x[16])))
            out.write(json.dumps(rec) + '\n'); out.flush()
            done[sd] = rec
            print(f"seed {sd:2d}: DE cost {rec['cost_de']:.3f} -> SLSQP {rec['cost_slsqp']} (viol {viol:.1e}) "
                  f"br {rec['br']} d {rec['dirn']:+d}, {rec['sec']} s", flush=True)
    rows = [done[k] for k in sorted(done)]
    ok_rows = [r for r in rows if r['slsqp_ok']]
    best1 = min(ok_rows, key=lambda r: r['cost_slsqp'])
    x1best = np.array(best1['x_slsqp'])
    np.save(HERE / 'results' / f'four_bar_result_x25{TAG}_slsqp.npy', x1best)
    O.E_REF = R.straightness_cont(x1best)
    print(f"step 1 best: seed {best1['seed']}, cost {best1['cost_slsqp']:.4f}, straightness "
          f"{O.E_REF[0]:.3f} / {O.E_REF[1]:.3f} mm", flush=True)
    F.report(x1best)

    # ---- step 2: force, from every DE result, two torque limits
    F.BUFFER = BUF2
    with open(J2, 'w') as out:
        for tmax in ((3.0,) if TAG else (3.56, 3.0)):
            O.T_MAX = tmax
            best = None
            for r in rows:
                x0 = np.array(r['x'])
                t = time.time()
                try:
                    x = x0
                    for _ in range(6):                    # restart SLSQP from its last point while not feasible
                        x, res, viol = O.stage2(x)
                        if viol < 1e-6:
                            break
                except Exception as e:
                    print(f'T<={tmax} seed {r["seed"]}: error {e}', flush=True)
                    continue
                Nab, RO2, T = O.fb1_loads(x, 2001)
                e = R.straightness_cont(x)
                pm = float(max(np.abs(Nab).max(), RO2.max()))
                ok = bool(viol < 1e-4)
                rec = dict(tmax=tmax, seed=r['seed'], ok=ok, viol=float(viol), pin=pm, AB=float(np.abs(Nab).max()),
                           AB_sign='T' if Nab[np.argmax(np.abs(Nab))] > 0 else 'C', O2=float(RO2.max()),
                           T=float(T.max()), e=[float(v) for v in e], x=x.tolist())
                out.write(json.dumps(rec) + '\n'); out.flush()
                print(f"T<={tmax} seed {r['seed']:2d} br {r['br']} d {r['dirn']:+d}: pin {pm:5.0f} N (AB {rec['AB']:.0f} "
                      f"{rec['AB_sign']}, O2 {rec['O2']:.0f}), T {rec['T']:.2f}, e {e[0]:.2f}/{e[1]:.2f}, "
                      f"{'OK' if ok else 'infeasible %.1e' % viol}, {time.time() - t:.0f} s", flush=True)
                if ok and (best is None or pm < best[0]):
                    best = (pm, r['seed'], x)
            if best:
                np.save(HERE / 'results' / f'four_bar_result_x25{TAG}_force_T{tmax:g}.npy', best[2])
                print(f'T<={tmax}: best seed {best[1]}, pin {best[0]:.1f} N', flush=True)
                F.report(best[2])
            else:
                print(f'T<={tmax}: no feasible result', flush=True)
