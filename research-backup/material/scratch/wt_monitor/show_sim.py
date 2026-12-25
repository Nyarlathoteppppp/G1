import json, sys
for l in open(sys.argv[1] if len(sys.argv) > 1 else "/tmp/claude-0/s/952302915169/scratchpad/wt_monitor/runs.jsonl"):
    r = json.loads(l)
    print(r["scene"], r["seed"], r["camera"], "knock", r["knock"], r["seconds"], "s", r["path_m"], "m |", r["case"], "|", r["state"], "conv", r["converged_s"], "adopted", r["adopted"], "err", r["final_error_deg_cm_ms"], "psnr", r.get("psnr_first_half"), r.get("psnr_second_half"), "changes", r["changes_s_ago"], "kf", r["keyframes"], r["cpu_ms"])
    for s in r["said"]: print("       ", s[0], s[1][20:])
