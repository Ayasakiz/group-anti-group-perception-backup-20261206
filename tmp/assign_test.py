import subprocess, sys
import numpy as np

sys.path.insert(0, "/mnt/d/1Projects/group-anti-group-perception/src/assoc_tracker_dual/scripts")
from multi_assoc_tracker_core import hungarian_assign

rng = np.random.default_rng(7)
cases = []
for _ in range(400):
    r = int(rng.integers(1, 15)); c = int(rng.integers(1, 15))
    m = rng.random((r, c)) * 2.0
    m[rng.random((r, c)) < 0.35] = np.inf
    cases.append(m)

lines = []
for m in cases:
    r, c = m.shape
    lines.append(f"{r} {c} " + " ".join("inf" if not np.isfinite(v) else f"{v:.12g}" for v in m.ravel()))
proc = subprocess.run(["/tmp/assign_dump"], input="\n".join(lines) + "\n",
                      capture_output=True, text=True, check=True)
out = proc.stdout.strip().splitlines()

bad = 0
cost_bad = 0
for m, line in zip(cases, out):
    parts = line.split()
    n = int(parts[0])
    cpp = {(int(parts[1 + 2 * i]), int(parts[2 + 2 * i])) for i in range(n)}
    py_matches, py_ur, py_uc = hungarian_assign(m, range(m.shape[0]), range(m.shape[1]))
    py = {(r, c) for r, c, _ in py_matches}
    if py != cpp:
        bad += 1
        cost_py = sum(m[r, c] for r, c in py)
        cost_cpp = sum(m[r, c] for r, c in cpp)
        if abs(cost_py - cost_cpp) > 1e-9 or len(py) != len(cpp):
            cost_bad += 1
            if cost_bad <= 3:
                print("OBJECTIVE MISMATCH", m.shape, len(py), len(cpp), cost_py, cost_cpp)
print(f"cases={len(cases)} assignment_set_diff={bad} objective_diff={cost_bad}")
