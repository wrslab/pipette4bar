# Optimization and figures

Code of the two-step dimensional optimization of the stacked four-bar linkages, the FB1 press-tip envelope, and
the scripts that reproduce the plotted figures of the paper (Figs. 3 to 6 and 7(a)). Licence: MIT.

```
software/
  optimization/   two-step linkage optimization (step 1: trajectory, step 2: joint forces) and stored results
    four_bar_opt.py       model of the dual four-bar, cost of step 1, differential evolution (DE)
    opt_slsqp_refine.py   step 1 refined by SLSQP (smooth constraints, continuous straightness)
    opt_force.py          step 2: minimize the largest FB1 pin force within a straightness tolerance, torque limit
    run_twostep.py        driver of both steps over 20 DE seeds (settings of the paper, see below)
    run_tol_sweep.py      step 2 repeated with the tolerances 0.5 and 1.0 mm (Fig. 6)
    results/              outputs of the runs used in the paper (npy: 18 design values; jsonl: one line per seed)
  envelope/       FB1 press tip: envelope face (stage 2) and circular nose (stage 1)
    opt_joint2.py         tip construction and contact evaluation (library)
    gen_case.py           press tip of the adopted design -> case18.json (contact, offset, torque over the stroke)
    case18.json           its output, read by figures/plot_paper_tip.py
  figures/        scripts of the paper figures; they write to figures/out/
    plot_paper_tip.py     Fig. 3   press tip, contact offset and motor torque
    fig_linkage.py        Fig. 4   lower bound of step 1 and the optimal dimensions (LaTeX labels)
    plot_results_compare.py  Figs. 5 and 6   with/without the force optimization; tolerance 0.1/0.5/1.0 mm
    fig7a_current.py      Fig. 7(a) motor current through both plunger stages (data/stall_log_*.csv)
    paper_style.py, latex_labels.py   common style (169.3 mm wide, Times 18 pt, 1.5 pt lines)
```

## Requirements

Python 3.10 (tested with 3.10.0) and

| Package | Tested version | Used by |
|---|---|---|
| numpy | 2.2.6 | all |
| scipy | 1.14.1 | optimization, envelope, figures |
| matplotlib | 3.9.2 | figures, design |
| shapely | 2.0.6 | envelope |
| opencv-python | 4.10.0 | figures (text glow) |
| pillow | 10.4.0 | figures (PDF from the PNG) |
| pyserial | 3.5 | control |

`fig_linkage.py` typesets its labels with LaTeX (matplotlib `text.usetex`), so it needs a LaTeX installation with the
`times` package; the other figure scripts use the Times New Roman font of the system.

```
pip install numpy scipy matplotlib shapely opencv-python pillow pyserial
```

## Coordinate frames

The optimization code (`optimization/`, `envelope/`, `figures/` and all files in `optimization/results/`) works in the
**model frame**: origin at the motor axis $O_1$, $y$ along the pipette, and both buttons on the line $x = -30$ mm. The
paper and `design/` use the **mirrored paper frame**, $x_\text{paper} = -x_\text{model}$, with the buttons on $x = 30$ mm;
angles are mirrored accordingly ($\theta \to 180^\circ - \theta$, and the signs of $\beta_k$, $\delta$, $\sigma_k$ and
the turning direction flip). The paper figures (Figs. 3 to 6) are drawn in the paper frame; the extra drawings
`fig_constraints` and `fig_linkage` of `fig_linkage.py` are in the model frame. The numbers (lengths, forces, torques,
errors) are the same in both frames.

## Reproducing the results

All commands are run from the folder of the script.

**Figures from the stored results (seconds to a minute each).**

```
cd figures
python plot_paper_tip.py ../envelope/case18.json   # Fig. 3  -> out/press_tip_curves
python fig_linkage.py                              # Fig. 4  -> out/fig_optimum (also fig_constraints, fig_linkage)
python plot_results_compare.py                     # Figs. 5, 6 -> out/res_forceopt, out/res_tolerance
python fig7a_current.py                            # Fig. 7(a) -> out/fig7a_current
```

The scripts print the values quoted in the paper, e.g. the largest coupler force 124.9 N and torque 2.78 N m with the
force optimization, 181.2 N and 4.19 N m without it, and the lower bound $J^\ast = 7.133$ at $f = 66.1$ mm.

**Press tip (seconds).**

```
cd envelope
python gen_case.py case18.json ../optimization/results/four_bar_result_x25_c80_lo-12.5_seed18_T3.npy 30 16
```

$L = 30$ mm/rad is the slope of the envelope and $\rho = 16$ mm the radius of the nose.

**Optimization from scratch (slow).** The paper settings are the joint range $-12.5 \le x_\text{model} \le 25$ mm,
crank pins at most $80^\circ$ from the axis, a free zone of 3 mm in step 1 and 4.5 mm in step 2 (room for the nose),
and a torque limit of 3.0 N m:

```
cd optimization
JX_LO=-12.5 CRANK_MAX_DEG=80 BUF2=4.5 python -u run_twostep.py     # 20 DE seeds + SLSQP + step 2: several hours
python -u run_tol_sweep.py 0.5 1.0                                 # step 2 with looser tolerances: minutes
```

`run_twostep.py` resumes from `results/twostep_..._step1.jsonl` if it exists; delete (or move) that file to rerun
step 1. The adopted design is the step-2 result of seed 18 (`results/four_bar_result_x25_c80_lo-12.5_seed18_T3.npy`,
the result with the lower torque once the press tip is included). On Windows, set the variables with `set JX_LO=-12.5`
etc. before the command.

## Not included

Figs. 1, 2 and 7(b), 7(c) are photographs, CAD views and video frames; the CAD model is in [`hardware/`](../hardware/README.md).

