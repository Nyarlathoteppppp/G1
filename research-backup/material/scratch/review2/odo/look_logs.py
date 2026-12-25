"""Reads the logs of the authors' fault-matrix runs (read only): which cases `stop=None` ended with a standing robot and passed?"""
import json, sys
from realtime.benchmarks.fault_matrix import CASES, violations
cases = {c.name: c for c in CASES}
for f in sys.argv[1:]:
    rows = [json.loads(x) for x in open(f) if x.startswith("{")]
    n = {}
    for r in rows:
        c = cases.get(r["case"])
        if c is None or c.stop is not None:
            continue
        n.setdefault(c.name, []).append(r)
    print(f, len(rows), "rows")
    for k, g in n.items():
        print(f"  {k:24s}", " | ".join(f"{r['scene'][:3]}{r['seed']} zero after {r['stopped_after']} walked {r['walked_m']} t {r['time_s']} rec {r['recoveries_in_fault']} viol {violations({"stamp_error_s": None} | r, cases[k])}" for r in g))
