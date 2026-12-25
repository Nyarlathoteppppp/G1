"""ORIGINAL combine() on a straight walk: how large a false rotation does aligning on positions only introduce? SYNTHETIC trajectories."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
from harness import *; from estimate import combine
from scipy.spatial.transform import Rotation
from scipy.ndimage import gaussian_filter1d
rng=np.random.default_rng(0)
for nm in ('syn_corrdoor','syn_office08'):
    g=np.load(f'{B}/data/{nm}/gt.npz'); R,p,t=g['R'],g['p'],g['times']; mv=t>=6; sp=p[mv]-p[mv].mean(0); sv=np.linalg.svd(sp,compute_uv=False)/np.sqrt(mv.sum())
    for amp in (.005,.01,.02):
        roll=[];tot=[];cr=[]
        for _ in range(40):
            d=lambda: np.stack([gaussian_filter1d(rng.normal(size=len(t)),80) for _ in range(3)],1); mk=lambda: (lambda x: x/x.std()*amp)(d())
            A=dict(R=R,t=p+mk(),v=np.zeros_like(p),times=t); b=dict(R=R,t=p+mk(),v=np.zeros_like(p),times=t); C=combine(A,b,6.0); e=Rotation.from_matrix(C['R']@np.transpose(R,(0,2,1))).as_rotvec(degrees=True); f=(p[-1]-p[0]); f/=np.linalg.norm(f); roll.append(np.abs(e@f).max()); tot.append(np.linalg.norm(e,axis=1).max()); cr.append(C['ang_diff'].max())
        print(f'{nm}: path spread (rms along principal axes) {np.round(sv,3)} m; drift {1e3*amp:.0f} mm rms per pass -> max rotation error of the averaged trajectory: median {np.median(tot):.2f} deg, worst {np.max(tot):.2f} deg (about travel axis {np.max(roll):.2f}); reported ang_diff max median {np.median(cr):.2f} deg')
for nm in ('syn_office20','syn_officelag','syn_office08'):
    T=np.load(f'{B}/out/{nm}_traj.npz'); 
    if 'ang_diff' in T: print(nm,'pipeline reported ang_diff median/max',np.round([np.median(T['ang_diff']),T['ang_diff'].max()],3))
