# Repeats runs of an earlier batch (same seeds and starts) with the code in the given root. usage: rerun.py ROOT old.txt out.txt jobs [seeds]
import sys, json, multiprocessing as mp
root=sys.argv[1]; sys.path.insert(0,root)
def go(job):
    sys.path.insert(0,root)
    from realtime.benchmarks.closed_loop_batch import one
    return one(job)
if __name__=='__main__':
    only=set(map(int,sys.argv[5].split(','))) if len(sys.argv)>5 else None
    rows=[json.loads(l) for l in open(sys.argv[2]) if l.startswith('{"scene"') and '"runs"' not in l]
    rows=[r for r in rows if only is None or r['seed'] in only]
    jobs=[(r['scene'],r['seed'],tuple(r['start']),'',90.0,None) for r in rows]
    n=ok=0
    with mp.get_context('fork').Pool(int(sys.argv[4]),maxtasksperchild=1) as pool, open(sys.argv[3],'w') as f:
        for r in pool.imap_unordered(go,jobs):
            f.write(json.dumps(r)+'\n'); f.flush(); n+=1; ok+=r['success']
            print(r['seed'],r['success'],r['time_s'],'gap',r['min_pedestrian_gap_m'],'clr',r['min_clearance_m'],'stand',r['standing_s'],r['collisions'],'FALLEN' if r['fallen'] else '',flush=True)
    print('success',ok,'of',n)
