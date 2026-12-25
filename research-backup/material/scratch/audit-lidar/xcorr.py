"""delta minimising | log( (R_i^T R_{i+s})^T  dR_gyro(c_i+d -> c_{i+s}+d) ) | ; gyro stamps = lidar time + d"""
import sys, pathlib; sys.path.insert(0,str(pathlib.Path(__file__).parent))
from harness import *
from scipy.spatial.transform import Rotation
def run(a,T,key='f',s=1,lo=8,hi=1e9,grid=np.arange(-0.03,0.0301,0.001)):
    R=T['R'+key]; c=T['times']; k=np.arange(int(np.searchsorted(c,lo)),min(int(np.searchsorted(c,hi)),len(c)-s-2)); dRl=np.einsum('nji,njk->nik',R[k],R[k+s]); out=[]
    for d in grid:
        A=a.at(c[k]+d); B=a.at(c[k+s]+d); dRg=np.einsum('nji,njk->nik',A,B); e=Rotation.from_matrix(np.einsum('nji,njk->nik',dRl,dRg)).as_rotvec(); e-=np.median(e,0)*1.0
        out.append(np.mean(np.minimum(np.linalg.norm(e,axis=1),0.02)**2))
    out=np.array(out); i=int(np.clip(np.argmin(out),1,len(grid)-2)); p=np.polyfit(grid[i-1:i+2]*1e3,out[i-1:i+2]*1e6,2); return -p[1]/2/p[0], np.sqrt(out.min())*1e3, np.sqrt(out[len(grid)//2])*1e3
if __name__=='__main__':
    data,st=sys.argv[1],float(sys.argv[2]); a=Flight(data,st,0.0)      # raw stamps
    for f in sys.argv[5:]:
        T=np.load(f); print(pathlib.Path(f).stem,' '.join(f's={s}: {run(a,T,"f",s,float(sys.argv[3]),float(sys.argv[4]))[0]:+.2f} ms (rms mrad min {run(a,T,"f",s,float(sys.argv[3]),float(sys.argv[4]))[1]:.2f}, at 0: {run(a,T,"f",s,float(sys.argv[3]),float(sys.argv[4]))[2]:.2f})' for s in (1,2)))
