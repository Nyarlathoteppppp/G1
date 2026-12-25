import sys, pathlib, time; H=pathlib.Path(__file__).parent; sys.path[:0]=[str(H),str(H.parent)]
import numpy as np
from gen import Traj, make
import scenes
which=sys.argv[1]; D=H.parent/'data'; t0=time.time()
def tr(name,static): z=np.load(H.parent/'g1'/f'{name}.npz'); return Traj(z['t'],z['R'],z['p'],static)
if which=='office20': n=make(D/'syn_office20',tr('office',6.0),scenes.office(),sig_r=0.02,sig_a=0.1)
if which=='office08': n=make(D/'syn_office08',tr('office',6.0),scenes.office(),sig_r=0.008,sig_a=0.05)
if which=='corr': n=make(D/'syn_corr',tr('corridor',6.0),scenes.corridor(False),sig_r=0.02,sig_a=0.1)
if which=='corrdoor': n=make(D/'syn_corrdoor',tr('corridor',6.0),scenes.corridor(True),sig_r=0.02,sig_a=0.1)
if which=='officebias': n=make(D/'syn_officebias',tr('office',6.0),scenes.office(),sig_r=0.02,sig_a=0.1,gbias=(0.01,-0.008,0.006),abias=(0.12,-0.10,0.15),gdrift=(2e-5,-2e-5,3e-5))
if which=='officelag': n=make(D/'syn_officelag',tr('office',6.0),scenes.office(),sig_r=0.02,sig_a=0.1,imu_stamp_delay=0.005)
if which=='nolever08': n=make(D/'syn_nolever08',tr('office',6.0),scenes.office(),sig_r=0.008,sig_a=0.05,rI=(0,0,0))
if which=='biglever08': n=make(D/'syn_biglever08',tr('office',6.0),scenes.office(),sig_r=0.008,sig_a=0.05,rI=(0.0,0.10,-0.20))
if which.startswith('thick'): n=make(D/('syn_'+which),tr('office',6.0),scenes.office(T=float(which[5:])/100),sig_r=0.02,sig_a=0.1)
print(which,'frames',n,'sec',round(time.time()-t0,1))
