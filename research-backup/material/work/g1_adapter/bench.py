"""Plays the perception process: reads the rings, writes COMMAND, computes rates and latencies. args: prefix seconds report out"""
import sys, time, json, os, numpy as np
from realtime.runtime import contract as C
prefix, seconds, out = sys.argv[1], float(sys.argv[2]), sys.argv[3]
cmd = C.slot(C.COMMAND, True, prefix=prefix)
t0=time.monotonic()
while True:
    try: imu, scan, robot, ad = C.ring(C.IMU,prefix=prefix), C.ring(C.SCAN,prefix=prefix), C.slot(C.ROBOT,prefix=prefix), C.slot(C.ADAPTER,prefix=prefix); break
    except FileNotFoundError:
        if time.monotonic()-t0>15: raise
        time.sleep(.05)
I,S,K,A=[],[],[],[]; k=0; nxt=0; end=time.monotonic()+seconds; t0=time.monotonic(); rob=0
while (now:=time.monotonic())<end:
    while (m:=imu.read()): I.append((m[1][0,0],m[0][0],time.monotonic()))
    while (m:=scan.read()): S.append((m[0][0],m[0][1],m[0][2],time.monotonic(),len(m[1])))
    if robot.read(): rob+=1
    a=ad.read()
    if a: A.append((a[0]["t"],a[0]["shadow"],a[0]["reasons"],a[0]["sent"],a[0]["last_code"]))
    if now>=nxt:
        nxt=now+0.05; v=0.5-0.0005*(k%400); k+=1
        t=time.monotonic(); cmd.write(np.array([v,0,0.0]),t=t,state="active" if now-t0>3 else "ready",observation_age=0.0); K.append((t,v))
    time.sleep(.0005)
print("last status", ad.read(only_new=False)[0])
json.dump({"imu":I,"scan":S,"cmd":K,"adapter":A,"lost":[imu.lost,scan.lost],"robot":rob,"load":os.getloadavg()},open(out,"w")); cmd.close()
