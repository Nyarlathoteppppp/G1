import sys,json
for f in sys.argv[1:]:
    for l in open(f):
        if not l.startswith('{'): 
            if l.strip(): print(f.split('/')[-1],l.strip()[:150])
            continue
        r=json.loads(l); print(f"{r['scene']:6s} {'legs' if 'legs' in r['method'] else 'imu ':4s} s{r['seed']} {r.get('variant',''):22s} end {r['end_error_m']:.3f} max {r['max_error_m']:.3f} head {r['max_heading_error_deg']:.2f} sig {r['sigma_end_m']:.3f} noaxis {r['scans_without_axis']:.2f} ms {r['ms_p50']}")
