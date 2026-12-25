import sys, time; sys.path.insert(0,'/home/user/G1'); sys.path.insert(0,'/home/user/G1/realtime/tests')
import numpy as np, tempfile
import importlib.util
spec=importlib.util.spec_from_file_location('tr','/home/user/G1/realtime/tests/test_runtime.py'); tr=importlib.util.module_from_spec(spec); spec.loader.exec_module(tr)
data,packets,truth=tr.run.__wrapped__() if hasattr(tr.run,'__wrapped__') else tr.run.__pytest_wrapped__.obj()
first=tr.feed(tr.MapServer(tr.g1.core_config()),packets); d=tempfile.mkdtemp(dir=sys.argv[1]); first.save(d)
print('keyframes',len(first.backend.keyframes),[np.round(k.T_map_imu[:2,3],2).tolist() for k in first.backend.keyframes])
for off in (0,20,45,70):
    second=tr.MapServer.load(tr.g1.core_config(),d); D=tr.make(tr.rot('z',1.1),[3.,-7.,.4])
    for k,p in enumerate(packets[off:]):
        q=tr.ScanPacket(**{**p.__dict__,'t':p.t+100,'session':2.0,'T_odom_imu':D@p.T_odom_imu})
        second.on_packet(q)
        c=second.backend.recent_cloud(); before=second.backend.localised
        t=time.perf_counter(); r=second.backend.relocalize(*c) if c is not None and k%5==0 and not before else None
        if r is not None:
            T=r.T_map_imu if r.T_map_imu is not None else None
            e=None if T is None else np.linalg.norm((tr.inv(p.T_odom_imu)@T)[:3,3])
            print(off,k,'ok',r.ok,{a:(round(float(b),3) if isinstance(b,(int,float,np.floating)) else b) for a,b in r.__dict__.items() if a not in('T_map_imu','candidates')},'err',None if e is None else round(float(e),3),'pts',len(c[0]),f'{(time.perf_counter()-t)*1e3:.0f} ms')
        if k>=45: break
