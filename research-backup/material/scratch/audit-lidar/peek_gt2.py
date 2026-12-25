import sys, zarr, numpy as np
np.set_printoptions(suppress=True,precision=5,linewidth=160)
root=sys.argv[1]
P=zarr.open(f'{root}/x/livox_points/livox_points',mode='r'); I=zarr.open(f'{root}/x/livox_imu/livox_imu',mode='r')
ts=P['timestamp'][:]; it=I['timestamp'][:]
print('scan ts',ts[:3],np.diff(ts[:5]),'n',len(ts),'dur',ts[-1]-ts[0])
print('imu ts',it[:3],'dt median',np.median(np.diff(it)),'max',np.diff(it).max(),'min',np.diff(it).min(),'first imu - first scan',it[0]-ts[0],'last',it[-1]-ts[-1])
v=P['valid'][:,0]; print('valid',v[:5],v.min(),np.median(v),v.max())
t=P['time'][:5]; 
for i in range(3):
    n=v[i]; print('time range scan',i,t[i,:n].min(),t[i,:n].max(), 'monotonic',np.all(np.diff(t[i,:n])>=0), t[i,:12])
line=P['line'][0,:200]; print('line',line[:20],np.unique(P['line'][0,:v[0]]))
tag=P['tag'][0,:v[0]]; print('tags',np.unique(tag,return_counts=True))
g=I['ang_vel'][:]; a=I['lin_acc'][:]
print('acc norm first 5s mean',np.linalg.norm(a[:1000].mean(0)),a[:1000].mean(0),a[:1000].std(0)); print('gyro first 5 s mean',g[:1000].mean(0),g[:1000].std(0))
# rolling std of gyro to find static windows
w=200
gs=np.array([np.linalg.norm(g[i:i+w].std(0)) for i in range(0,len(g)-w,w)])
print('gyro std per 1 s:', np.round(gs[:60],4)); print('tail', np.round(gs[-40:],4))
x=P['points'][100,:v[100]]; r=np.linalg.norm(x,axis=1); print('range pct',np.percentile(r,[0,5,25,50,75,95,100])); print('zeros',np.mean(r<0.1))
print('z pct',np.percentile(x[r>0.1][:,2],[0,5,25,50,75,95,100]))
D=zarr.open(f'{root}/x/dlio_map_odometry/dlio_map_odometry',mode='r'); dp=D['pose_pos'][:]; dt=D['timestamp'][:]
print('dlio bbox',dp.min(0),dp.max(0),'len',np.linalg.norm(np.diff(dp,axis=0),axis=1).sum()); print('dlio start',dt[0]-ts[0],dt[-1]-ts[-1])
Q=zarr.open(f'{root}/x/prism_position/prism_position',mode='r'); q=Q['point'][:]; qt=Q['timestamp'][:]
print('prism bbox',q.min(0),q.max(0),'n',len(q),'rate',1/np.median(np.diff(qt)),qt[0]-ts[0],qt[-1]-ts[0],'path',np.linalg.norm(np.diff(q[::20],axis=0),axis=1).sum())
np.savez(f'{sys.argv[2]}/gt_small.npz',scan_ts=ts,imu_ts=it,gyro=g,acc=a,dlio_t=dt,dlio_p=dp,dlio_q=D['pose_orien'][:],prism=q,prism_t=qt)
