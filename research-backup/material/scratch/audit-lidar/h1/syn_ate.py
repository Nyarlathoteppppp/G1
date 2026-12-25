"""Forward / reverse / combined accuracy of the ORIGINAL pipeline against synthetic truth. Reports (a) error with first pose fixed (online meaning) and (b) after rigid SE3 alignment (ATE)."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B]
import numpy as np
from scipy.spatial.transform import Rotation
def al(p,q,yaw_only=False):
    pc,qc=p.mean(0),q.mean(0)
    if yaw_only:
        H=(p-pc)[:,:2].T@(q-qc)[:,:2]; a=np.arctan2(H[0,1]-H[1,0],H[0,0]+H[1,1]); R=Rotation.from_euler('z',a).as_matrix()
    else: R=Rotation.align_vectors(q-qc,p-pc)[0].as_matrix()
    return (p-pc)@R.T+qc,R
def main():
  for n in sys.argv[1:]:
      g=np.load(f'{B}/data/{n}/gt.npz'); T=np.load(f'{B}/out/{n}_traj.npz'); path=np.linalg.norm(np.diff(g['p'],axis=0),axis=1).sum()
      print(f'== {n}  frames {len(g["p"])} path {path:.1f} m')
      for nm,Rk,tk in (('forward','Rf','tf'),('reverse','Rr','tr'),('combined','Rc','tc')):
          if Rk not in T: continue
          R,t=T[Rk],T[tk]; m=min(len(t),len(g['p'])); t=t[:m]; R=R[:m]
          e,Ra=al(t,g['p'][:m]); e=np.linalg.norm(e-g['p'][:m],axis=1); dR=np.degrees(Rotation.from_matrix(np.einsum('ij,njk->nik',Ra,R)@np.transpose(g['R'][:m],(0,2,1))).magnitude())
          R0=g['R'][0]@R[0].T; f=(t-t[0])@R0.T+g['p'][0]-g['p'][:m]
          print(f'   {nm:9s} ATE(SE3) rmse {100*np.sqrt((e**2).mean()):.2f} cm max {100*e.max():.2f} cm | rot after align median {np.median(dR):.3f} max {dR.max():.3f} deg | first-pose-fixed: rmse {100*np.sqrt((f**2).sum(1).mean()):.2f} cm, end {100*np.linalg.norm(f[-1]):.2f} cm, end z {100*f[-1,2]:+.2f} cm')

if __name__=='__main__': main()
