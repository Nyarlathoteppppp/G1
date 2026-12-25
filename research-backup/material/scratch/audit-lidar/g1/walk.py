"""Headless MuJoCo G1 (12dof legs) + unitree_rl_gym pretrained policy. Records base pose/twist at 500 Hz. SIMULATION ONLY."""
import sys, numpy as np, mujoco, torch
torch.set_num_threads(1)
root='/home/user/ref/unitreerobotics/unitree_rl_gym'
out=sys.argv[1]
m=mujoco.MjModel.from_xml_path(root+'/resources/robots/g1_description/scene.xml'); d=mujoco.MjData(m); m.opt.timestep=0.002
policy=torch.jit.load(root+'/deploy/pre_train/g1/motion.pt')
kps=np.array([100,100,100,150,40,40]*2,float); kds=np.array([2,2,2,4,2,2]*2,float)
dq0=np.array([-.1,0,0,.3,-.2,0]*2); cmd_scale=np.array([2,2,.25])
def cmd_at(t):
    # stand 0-6 s is not supported well by this policy (it steps in place); segments below
    segs=[(0,4,(0,0,0)),(4,24,(.5,0,0)),(24,40,(.8,0,0)),(40,52,(.5,0,.5)),(52,64,(.5,0,-.5)),(64,76,(0,0,.8)),(76,88,(1.0,0,0)),(88,96,(.5,0,0)),(96,110,(0.3,0,0))]
    for a,b,c in segs:
        if a<=t<b: return np.array(c,float),(a,b,c)
    return np.zeros(3),None
action=np.zeros(12,np.float32); target=dq0.copy(); obs=np.zeros(47,np.float32); N=int(110/0.002); rec=np.zeros((N,1+7+6+3+3))
def grav(q): w,x,y,z=q; return np.array([2*(-z*x+w*y),-2*(z*y+w*x),1-2*(w*w+z*z)])
for i in range(N):
    d.ctrl[:]=(target-d.qpos[7:])*kps-d.qvel[6:]*kds
    mujoco.mj_step(m,d); t=(i+1)*0.002
    c,_=cmd_at(t)
    if (i+1)%10==0:
        ph=(t%0.8)/0.8
        obs[:3]=d.qvel[3:6]*.25; obs[3:6]=grav(d.qpos[3:7]); obs[6:9]=c*cmd_scale; obs[9:21]=d.qpos[7:]-dq0; obs[21:33]=d.qvel[6:]*.05; obs[33:45]=action; obs[45:47]=[np.sin(2*np.pi*ph),np.cos(2*np.pi*ph)]
        with torch.no_grad(): action=policy(torch.from_numpy(obs).unsqueeze(0)).numpy().squeeze().copy()
        target=action*.25+dq0
    rec[i,0]=t; rec[i,1:8]=d.qpos[:7]; rec[i,8:14]=d.qvel[:6]; rec[i,14:17]=c; rec[i,17:20]=d.qacc[:3]
    if d.qpos[2]<0.5: print('FELL at',t); break
np.save(out,rec[:i+1]); print('saved',i+1,'final pos',d.qpos[:3])
