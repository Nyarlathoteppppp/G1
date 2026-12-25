"""MuJoCo G1 policy following waypoints (pure pursuit on velocity commands). SIMULATION ONLY.
usage: out.npz speed x0,y0 x1,y1 ...   -> lidar-frame trajectory in the waypoint frame at 500 Hz"""
import sys, numpy as np, mujoco, torch
from scipy.spatial.transform import Rotation
torch.set_num_threads(1)
root='/home/user/ref/unitreerobotics/unitree_rl_gym'
out=sys.argv[1]; V=float(sys.argv[2]); W=np.array([[float(v) for v in a.split(',')] for a in sys.argv[3:]])
h0=np.arctan2(*(W[1]-W[0])[::-1]); T0=np.array([[np.cos(h0),-np.sin(h0)],[np.sin(h0),np.cos(h0)]])
m=mujoco.MjModel.from_xml_path(root+'/resources/robots/g1_description/scene.xml'); d=mujoco.MjData(m); m.opt.timestep=0.002
policy=torch.jit.load(root+'/deploy/pre_train/g1/motion.pt')
kps=np.array([100,100,100,150,40,40]*2,float); kds=np.array([2,2,2,4,2,2]*2,float); dq0=np.array([-.1,0,0,.3,-.2,0]*2); cmd_scale=np.array([2,2,.25])
seg=np.linalg.norm(np.diff(W,axis=0),axis=1); S=np.r_[0,np.cumsum(seg)]; L=S[-1]
def at(s): s=min(max(s,0),L); i=min(np.searchsorted(S,s,'right')-1,len(seg)-1); return W[i]+(W[i+1]-W[i])*(s-S[i])/seg[i]
fine=np.arange(0,L,0.02); P=np.array([at(s) for s in fine])
action=np.zeros(12,np.float32); target=dq0.copy(); obs=np.zeros(47,np.float32); rec=[]; prog=0; i=0; tend=None; c=np.zeros(3)
def grav(q): w,x,y,z=q; return np.array([2*(-z*x+w*y),-2*(z*y+w*x),1-2*(w*w+z*z)])
while True:
    d.ctrl[:]=(target-d.qpos[7:])*kps-d.qvel[6:]*kds; mujoco.mj_step(m,d); i+=1; t=i*0.002
    if i%10==0:
        xy=T0@d.qpos[:2]+W[0]; yaw=np.arctan2(*(T0@Rotation.from_quat(d.qpos[[4,5,6,3]]).as_matrix()[:2,0])[::-1])
        k0=int(prog/0.02); k1=min(k0+60,len(P)); prog=max(prog,fine[k0+np.argmin(np.linalg.norm(P[k0:k1]-xy,axis=1))]) if k0<len(P) else L
        g=at(prog+0.55); e=np.arctan2(g[1]-xy[1],g[0]-xy[0])-yaw; e=np.arctan2(np.sin(e),np.cos(e))
        if prog>=L-0.12 and tend is None: tend=t+4.0
        c=np.array([V*max(0,np.cos(e))**2,0,np.clip(1.6*e,-.8,.8)]) if (tend is None and t>1.0) else np.zeros(3)
        ph=(t%0.8)/0.8; obs[:3]=d.qvel[3:6]*.25; obs[3:6]=grav(d.qpos[3:7]); obs[6:9]=c*cmd_scale; obs[9:21]=d.qpos[7:]-dq0; obs[21:33]=d.qvel[6:]*.05; obs[33:45]=action; obs[45:47]=[np.sin(2*np.pi*ph),np.cos(2*np.pi*ph)]
        with torch.no_grad(): action=policy(torch.from_numpy(obs).unsqueeze(0)).numpy().squeeze().copy()
        target=action*.25+dq0
    rec.append(np.r_[t,d.qpos[:7],d.qvel[:6]])
    if d.qpos[2]<0.5: print('FELL',t); break
    if (tend is not None and t>tend) or t>400: break
r=np.array(rec); Rb=Rotation.from_quat(r[:,[5,6,7,4]]).as_matrix(); T3=np.eye(3); T3[:2,:2]=T0
T=np.array([-0.0039635+0.0002835,0.00003,0.044+0.428434]); Rm=Rotation.from_euler('xyz',[np.pi,0.05112069379,0]).as_matrix()
pL=r[:,1:4]+np.einsum('nij,j->ni',Rb,T); R=np.einsum('ij,njk->nik',T3,Rb@Rm); p=pL@T3.T; p[:,:2]+=W[0]
np.savez(out,t=r[:,0],R=R,p=p,w=r[:,11:14]@Rm); print('duration',r[-1,0],'progress',prog,'of',L,'lidar z',p[:,2].mean())
