"""REAL public data (hits/passes on rope voxels saved by p3_beams2.py). Emulate the standard per-scan occupancy update (OctoMap defaults: +0.85 / -0.40, clamp [-2,3.5], occupied if log-odds>0; one update per voxel per scan, hit wins)
and compare with 'sticky' and with an independent-beam confidence rule. Question: after a rope voxel has been hit, does the map keep it?"""
import numpy as np
for vs in (10,5):
    r=np.load(f'p3_beams2_{vs}.npy'); vox=np.unique(r[:,0]); R=[]
    for v in vox:
        x=r[r[:,0]==v]; x=x[np.argsort(x[:,1])]; l=0.0; occ=[]; seen=False; erased=0; was=False
        for (_,i,d,h,p) in x:
            l=min(3.5,l+0.85) if h>0 else max(-2.0,l-0.4); o=l>0; seen|=h>0; occ.append((d,o,seen)); erased+=(was and not o); was=o
        occ=np.array(occ,float); near=occ[(occ[:,0]<1.5)]; ah=occ[occ[:,2]>0]
        R.append((occ[-1,1],near[:,1].mean() if len(near) else np.nan,ah[:,1].mean() if len(ah) else np.nan,erased,seen,occ[:,1].max()))
    R=np.array(R,float); s=R[:,4]>0
    print(f'voxel {vs} cm: rope voxels {len(R)}, ever hit {s.mean():.2f}, ever labelled occupied {R[:,5].mean():.2f}, still occupied at the end {R[:,0].mean():.2f}; time share labelled occupied when <1.5 m away: {np.nanmean(R[:,1]):.2f}; after the first hit: {np.nanmean(R[s,2]):.2f}; occupied->free erasures per voxel (median) {np.median(R[s,3]):.0f}')
