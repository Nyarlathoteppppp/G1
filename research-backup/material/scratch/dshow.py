import sys,json,glob
for f in sys.argv[1:]:
    for l in open(f):
        if not l.startswith('{'): 
            if 'Error' in l: print(l)
            continue
        r=json.loads(l); print(f"{r['scene']:6}{r['method'][-6:]:7}s{r['seed']} {r.get('variant','')[:14]:14}{'f+ex' if 'excess' in r.get('variant','') else 'fine' if 'level_choice' in r.get('variant','') else 's2  ' if 'spread=2' in r.get('variant','') else 'prof' if 'rise' in r.get('variant','') else '    '} end {r['end_error_m']:.3f} max {r['max_error_m']:.3f} head {r['max_heading_error_deg']:.2f} sig {r['sigma_end_m']:.3f} e/s {r['error_over_sigma_end']} stop {r['error_at_stop_m']} noaxis {r['scans_without_axis']} ms {r['ms_p50']}")
