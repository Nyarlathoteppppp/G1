import sys; sys.path.insert(0,'/home/user/work/audit/wt3'); from wt_gate import *
for lv in (3,1):
    for rat in (0.,None):
        for leg in (None,1.02):
            o=[]
            for s in range(3):
                r=run('syn_corrdoor',19.,leg=leg,seed=s,levels=lv,**({} if rat is None else dict(degeneracy_ratio=rat))); e=r['e']; o.append(f'max {e.max():.2f} end {e[-1]:.2f}')
            print('levels',lv,'ratio',rat,'legs',leg is not None,o,flush=True)
