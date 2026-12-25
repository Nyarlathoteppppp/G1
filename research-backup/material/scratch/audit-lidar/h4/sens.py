"""H4/H6 sensitivity with the G1 gait (SYNTHETIC). Side check on, so the thin-wall effect does not mask the result."""
import sys; B='/tmp/claude-0/s/952302915169/scratchpad/audit-lidar'; sys.path[:0]=[B,B+'/thin',B+'/h1']
from run import *
def go(n,delay=0.0,side=True,seeds=(511,512)):
    g=np.load(f'{B}/data/{n}/gt.npz'); a=Flight(f'{B}/data/{n}',6,delay); o=[]
    for sd in seeds: R,t,c=forward(a,1.236,side,sd); e,Ra=al(t,g['p']); e=np.linalg.norm(e-g['p'],axis=1); dR=np.degrees(Rotation.from_matrix(np.einsum('ij,njk->nik',Ra,R)@np.transpose(g['R'],(0,2,1))).magnitude()); o.append((100*np.sqrt((e**2).mean()),100*e.max(),np.median(dR),dR.max()))
    o=np.array(o).mean(0); up=a.first_R.T@[0,0,1.]; ut=g['R'][0].T@[0,0,1.]; tilt=np.degrees(np.arccos(np.clip(up@ut,-1,1)))
    print(f'{n:16s} run delay {delay:+5.0f} ms: ATE {o[0]:.2f} cm, max {o[1]:.2f} cm, rot median {o[2]:.3f} deg max {o[3]:.2f} deg, initial tilt error {tilt:.2f} deg',flush=True)
for n in ('syn_office08','syn_nolever08','syn_biglever08','syn_office20','syn_officebias'): go(n)
for d in (-20,-10,-5,5,10,20,50): go('syn_office08',d)
