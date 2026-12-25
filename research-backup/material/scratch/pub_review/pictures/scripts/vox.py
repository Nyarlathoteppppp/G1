import numpy as np, os
S='/tmp/claude-0/s/952302915169/scratchpad/show/'
for f in ['close.npz','close_wrong.npz','close_found.npz','found.npz','corridor.npz','grow3.npz']:
    z=np.load(S+f); print(f, z.files, 'voxel', z['voxel'] if 'voxel' in z.files else None, {k:z[k] for k in z.files if k in ('held_e2','T','T_ref','dt') and False})
z=np.load(S+'close.npz'); print('held_k',z['held_k']); e=z['held_e2']; k=z['held_k']; i=list(k).index(440); print('psnr of 440', -10*np.log10(e[i]) if e[i]>0 else None, 'median', np.median(-10*np.log10(e)), 'all', np.round(-10*np.log10(e),1))
for f in ['close_wrong.npz','close_found.npz']:
    y=np.load(S+f); e2=y['held_e2']; k2=y['held_k']; i=list(k2).index(440); print(f,'psnr of 440', -10*np.log10(e2[i]))
print(z['trajectory'].shape, z['trajectory'][-1][0]-z['trajectory'][0][0])
