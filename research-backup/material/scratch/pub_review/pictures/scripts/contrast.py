import numpy as np
def hexrgb(h): h=h.lstrip('#'); return tuple(int(h[i:i+2],16) for i in (0,2,4))
def lin(c):
    c=np.asarray(c,float)/255; return np.where(c<=0.04045,c/12.92,((c+0.055)/1.055)**2.4)
def lum(c): r,g,b=lin(c); return 0.2126*r+0.7152*g+0.0722*b
def cr(a,b):
    a,b=lum(a),lum(b); a,b=max(a,b),min(a,b); return (a+0.05)/(b+0.05)
themes={'light':dict(page='#ffffff',ink='#1f2328',soft='#59636e',grid='#e3e8ed',rest='#a4afba',accent='#00907f'),
        'dark':dict(page='#0d1117',ink='#f0f6fc',soft='#9198a1',grid='#262c36',rest='#656c76',accent='#2bb5a3')}
for t,c in themes.items():
    for k in ('ink','soft','rest','accent','grid'):
        print(t,k,'on page %.2f'%cr(hexrgb(c[k]),hexrgb(c['page'])))
    print(t,'accent vs rest %.2f'%cr(hexrgb(c['accent']),hexrgb(c['rest'])))
# Vienot/Brettel style simulation (Machado 2009, severity 1.0)
M={'protan':[[0.152286,1.052583,-0.204868],[0.114503,0.786281,0.099216],[-0.003882,-0.048116,1.051998]],
   'deutan':[[0.367322,0.860646,-0.227968],[0.280085,0.672501,0.047413],[-0.011820,0.042940,0.968881]],
   'tritan':[[1.255528,-0.076749,-0.178779],[-0.078411,0.930809,0.147602],[0.004733,0.691367,0.303900]]}
def enc(x): x=np.clip(x,0,1); return np.where(x<=0.0031308,12.92*x,1.055*x**(1/2.4)-0.055)*255
def sim(c,k): return enc(np.array(M[k])@lin(c))
def lab(c):
    x=lin(c); A=np.array([[0.4124,0.3576,0.1805],[0.2126,0.7152,0.0722],[0.0193,0.1192,0.9505]])@x/np.array([0.95047,1,1.08883])
    f=np.where(A>0.008856,np.cbrt(A),7.787*A+16/116); return np.array([116*f[1]-16,500*(f[0]-f[1]),200*(f[1]-f[2])])
def de(a,b): return np.linalg.norm(lab(a)-lab(b))
pairs={'teal path vs white route':((94,234,212),(255,255,255)),
       'teal path vs floor beige':((94,234,212),(196,184,170)),
       'orange circle vs red extinguisher':((244,114,48),(200,40,40)),
       'chart accent vs rest light':(hexrgb('#00907f'),hexrgb('#a4afba')),
       'chart accent vs rest dark':(hexrgb('#2bb5a3'),hexrgb('#656c76')),
       'office teal vs blue-grey':((69,239,212),(138,166,206)),
       'office orange vs blue-grey':((255,172,71),(138,166,206)),
       'office teal vs orange':((69,239,212),(255,172,71))}
for n,(a,b) in pairs.items():
    print('%-36s normal dE %.0f'%(n,de(a,b)),' '.join('%s %s/%s dE %.0f'%(k,tuple(sim(a,k).astype(int)),tuple(sim(b,k).astype(int)),de(sim(a,k),sim(b,k))) for k in M))
