import numpy as np
def ov(R,t,W,H,fx,fy,cx,cy,r=3.0):
    az=np.deg2rad(np.arange(-180,180,0.5));el=np.deg2rad(np.arange(-7,52,0.5));A,E=np.meshgrid(az,el);w=np.cos(E)
    P=np.stack([np.cos(E)*np.cos(A),np.cos(E)*np.sin(A),np.sin(E)],-1)*r
    C=P@R.T+t;z=C[...,2];u=fx*C[...,0]/np.where(z>0,z,1)+cx;v=fy*C[...,1]/np.where(z>0,z,1)+cy
    m=(z>0.1)&(u>=0)&(u<W)&(v>=0)&(v<H);f=(w*m).sum()/w.sum()
    uu,vv=np.meshgrid(np.arange(0,W,4),np.arange(0,H,4));d=np.stack([(uu-cx)/fx,(vv-cy)/fy,np.ones_like(uu,float)],-1);d/=np.linalg.norm(d,axis=-1,keepdims=True);L=(d*r-t)@R;e=np.degrees(np.arcsin(L[...,2]/np.linalg.norm(L,axis=-1)));g=((e>=-7)&(e<=52)).mean()
    return f,g
stock=np.array([[0,1,0],[-.70303,0,.71116],[.71116,0,.70303]]),np.array([.0325,.04331,-.0376])
geo=np.array([[.009299,.999946,.004554],[-.145305,-.003154,.989382],[.989343,-.009862,.145268]]),np.array([.029657,-.08967,-.154479])
for n,(R,t) in dict(stock=stock,geoflow_chest=geo).items():
    for lab,k in dict(vga43=(640,480,607,607,320,247),wide169=(1280,720,910,910,640,365)).items():
        f,g=ov(R,t,*k);print(n,lab,'LiDAR solid angle inside image %.1f%%'%(100*f),' image area with LiDAR coverage %.1f%%'%(100*g),'optical-axis down-angle rel. LiDAR plane %.1f deg'%np.degrees(np.arcsin(R[2,2])))
# required number of cameras with 69 deg HFOV for full ring
print('full azimuth needs >=',int(np.ceil(360/69)),'D435i-class RGB cameras')
