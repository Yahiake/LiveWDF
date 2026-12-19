#!/usr/bin/env python3
"""Diag: summarise an LWDF_ELIM_REPLAY csv. usage: elim_replay_summary.py <csv> <weights.txt (bench stderr)>
Weighted work per 128-sample block in ns from the bench's own per-operation timings (relative weights only)."""
import csv, re, sys
import numpy as np

rows = list(csv.DictReader(open(sys.argv[1])))[2:]  # skip warm-up blocks
log = open(sys.argv[2]).read()
dev = {int(m[0]): (int(m[1]), float(m[2]), float(m[3])) for m in re.findall(r"weight: dev (\d+) kind (\d+) eval ([\d.]+) ns, with J ([\d.]+)", log)}
n_all = int(re.search(r"\.(\d+)p$", sys.argv[1])[1])
cf = float(re.search(r"closed form ([\d.]+)", log)[1])
lu = {int(n): float(t) for n, t in re.findall(r"LU\+solve n=(\d+) ([\d.]+)", log)}
# A device evaluation is with J on fresh Newton iterates and without in line trials; average the two, per kind.
wk = {k: np.mean([(e + j) / 2 for kk, e, j in dev.values() if kk == k]) for k in (0, 3)}
jD = np.mean([j for kk, e, j in dev.values() if kk == 0])
nT = (n_all - 6) // 2
eA = (nT * wk[0] + 2 * wk[3]) / (nT + 2); eR = ((nT - 1) * wk[0] + 2 * wk[3]) / (nT + 1)
luA, luR = lu[n_all], lu[n_all - 2]
col = lambda k: np.array([float(r[k]) for r in rows])
work = {
    "A today": col("A_evals") * eA + col("A_lu") * luA + (col("A_back") - col("A_lu")) * luA * 0.25,
    "B elim": col("B_evals") * eR + col("B_drvJ") * jD + col("B_cf") * cf + col("B_lu") * luR + (col("B_back") - col("B_lu")) * luR * 0.25,
    "C floor": col("C_evals") * eR + col("C_cf") * cf + col("C_lu") * luR + (col("C_back") - col("C_lu")) * luR * 0.25,
}
q = lambda x: (np.median(x), np.percentile(x, 99))
print(f"blocks {len(rows)}  A replica vs real mismatched samples {int(col('mismatchA').sum())}  "
      f"real evals/block p50 {q(col('real_evals'))[0]:.0f} p99 {q(col('real_evals'))[1]:.0f}  A evals p50 {q(col('A_evals'))[0]:.0f} p99 {q(col('A_evals'))[1]:.0f}")
for k, w in work.items():
    m, p = q(w)
    print(f"{k:8s} work/block ns p50 {m:8.0f} p99 {p:8.0f}")
for k in ("B elim", "A today"):
    m, p = q(work[k] / work["C floor"]); print(f"ratio {k}/floor per block p50 {m:.2f} p99 {p:.2f}; p50s {q(work[k])[0]/q(work['C floor'])[0]:.2f} p99s {q(work[k])[1]/q(work['C floor'])[1]:.2f}")
m, p = q(work["B elim"] / work["A today"]); print(f"ratio B/A per block p50 {m:.2f} p99 {p:.2f}")
S = 128 * len(rows)
for a in "ABC":
    print(a, " ".join(f"{f} {col(a+'_'+f).sum()/S:.3f}" for f in ("iters", "evals", "drvJ", "cf", "lu", "trials", "rej", "flips", "gridTr")),
          " ".join(f"{f} {int(col(a+'_'+f).sum())}" for f in ("fails", "near", "verifyFails", "verifyNear", "multiFlip")),
          f"maxDv {col(a+'_maxDv').max():.3g} maxF {col(a+'_maxF').max():.3g}")
print(f"weights ns: eval all {eA:.0f} rest {eR:.0f} drvJ {jD:.0f} cf {cf:.0f} LU {luA:.0f}/{luR:.0f}")
