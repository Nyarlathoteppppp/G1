import time, threading, random, numpy as np, os
from realtime.g1_adapter.motion import *
from realtime.g1_adapter import messages as M
from realtime.g1_adapter.dds_source import SensorHub
from realtime.runtime.contract import RobotState
# 1 flood
class P:
    n=0
    def set_velocity(self,*a): self.n+=1; time.sleep(0.003); return 0
p=P(); s=SportSink(p).start()
class Slow(P):
    pass
def loop(sec):
    e=time.monotonic()+sec
    while time.monotonic()<e: s.drive(np.array([.3,0,0]),time.monotonic()); time.sleep(.01)
loop(.5); a=p.n; loop(1.0); print("normal rate",p.n-a)
s.stop(); s.drive(np.array([.3,0,0]),time.monotonic()); a=p.n; loop(1.0); print("rate after stop+drive in one RPC",p.n-a)
s.stop(); time.sleep(.5); s.close()
# 2 latch
g=MotionGate(Permit(True,True,"x")); v=np.array([.3,0,0])
def ev(now,state,t,rt=None,active=False): return g.evaluate(now,v,{"t":t,"state":state},RobotState(t=rt or now,fsm_id=500,remote_t=now,remote_active=active)).reasons
ev(10,"active",10); ev(10.1,"active",10.1,active=True); print("after takeover",ev(11,"active",11)); ev(11.1,"hold",11.1); print("after hold",ev(11.2,"active",11.2))
ev(12,"active",12,active=True); ev(12.1,"ready",9.0); print("after stale ready header",ev(12.2,"active",12.2))
print("low state newer than loop start", ev(13,"active",13,rt=13.00005))
# fuzz
rng=random.Random(0); samples={"imu":(M.encode_imu(5,[0]*3,[0,0,1]),M.decode_imu)}
pp=np.zeros(50,M.FACTORY_POINT); pp["x"]=1; pp["time"]=np.arange(50)*1e6
samples["cloud"]=(M.encode_cloud(5,pp),M.decode_cloud); samples["sport"]=(M.CdrWriter().put("I",1,2,3).put("f",0.).done(),M.decode_sport_state)
b=bytearray(4+M.LOW_STATE_SIZE); b[1]=1; samples["low"]=(bytes(b),M.decode_low_state)
import collections, warnings; warnings.simplefilter("error"); c=collections.Counter()
for k,(d,f) in samples.items():
    for _ in range(20000):
        x=bytearray(d)
        for _ in range(rng.randint(1,4)): x[rng.randrange(min(len(x),300))]=rng.choice([0,1,255,rng.randrange(256)])
        if rng.random()<.2: x=x[:rng.randrange(len(x))]
        try: f(bytes(x)); c[k,"ok"]+=1
        except M.BadMessage: c[k,"bad"]+=1
        except BaseException as e: c[k,type(e).__name__+str(e)[:70]]+=1
print(c)
