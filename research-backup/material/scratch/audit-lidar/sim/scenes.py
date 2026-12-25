import numpy as np
def box(x0,x1,y0,y1,z0,z1,yaw=0.0): return [(x0+x1)/2,(y0+y1)/2,(z0+z1)/2,(x1-x0)/2,(y1-y0)/2,(z1-z0)/2,yaw]
def rbox(cx,cy,cz,lx,ly,lz,yaw): return [cx,cy,cz,lx/2,ly/2,lz/2,yaw]
def chair(x,y,yaw):
    c,s=np.cos(yaw),np.sin(yaw); b=[rbox(x,y,0.45,0.46,0.46,0.07,yaw), rbox(x-0.21*c,y-0.21*s,0.75,0.05,0.44,0.5,yaw), rbox(x,y,0.25,0.05,0.05,0.36,yaw)]
    for k in range(5):
        a=yaw+2*np.pi*k/5; b.append(rbox(x+0.16*np.cos(a),y+0.16*np.sin(a),0.055,0.30,0.045,0.045,a))
    return b
def desk(x,y,yaw,l=1.4,w=0.7):
    c,s=np.cos(yaw),np.sin(yaw); b=[rbox(x,y,0.735,l,w,0.03,yaw)]
    for k in (-1,1): b.append(rbox(x+k*(l/2-0.03)*c,y+k*(l/2-0.03)*s,0.36,0.04,w-0.1,0.72,yaw))
    b.append(rbox(x-0.1*(-s),y-0.1*c,0.95,0.55,0.04,0.32,yaw)); return b
def office(with_chair=None,T=0.12):
    B=[box(-6,20,-4,11,-0.5,0.0), box(-6,20,-4,11,2.8,3.2)]                       # floor, ceiling
    B+=[box(-T,0,0,9,0,2.8), box(14,14+T,0,9,0,2.8), box(-T,14+T,9,9+T,0,2.8)]      # room walls
    B+=[box(-4,6.0,-T,0,0,2.8), box(7.2,18,-T,0,0,2.8), box(6.0,7.2,-T,0,2.1,2.8)]  # south wall with door
    B+=[box(-4,18,-2.4-T,-2.4,0,2.8), box(-4-T,-4,-2.4,0,0,2.8), box(18,18+T,-2.4,0,0,2.8)]  # corridor
    for x in (-1.5,2.5,9.5,13.5): B.append(box(x,x+1.0,-0.02,0.06,0,2.05))
    B+=[box(4.6,5.0,4.3,4.7,0,2.8), box(9.4,9.8,4.3,4.7,0,2.8)]                    # columns
    for x in (0.0,0.95,1.9): B.append(box(x,x+0.9,8.55,9,0,1.8))
    for x in (11.2,12.15): B.append(box(x,x+0.9,8.55,9,0,2.0))
    B+=[box(13.55,14,2.0,2.9,0,1.2), box(13.55,14,3.0,3.9,0,1.2)]
    for i,x in enumerate((3.0,7.2,11.4)):
        for j,y in enumerate((3.2,6.4)):
            B+=desk(x,y,0.0); B+=desk(x,y+0.72,np.pi); B+=chair(x+0.1,y-0.75,np.pi/2+0.3*(i-1)); B+=chair(x-0.1,y+1.45,-np.pi/2+0.25*j)
    if with_chair is not None: B+=chair(*with_chair)
    return np.array(B)
def corridor(doors=False,L=(-6,56),w=2.4,h=2.7):
    x0,x1=L; T=0.2; B=[box(x0,x1,-w,w,-0.5,0), box(x0,x1,-w,w,h,h+.4)]
    if not doors: B+=[box(x0,x1,w/2,w/2+T,0,h), box(x0,x1,-w/2-T,-w/2,0,h)]
    else:
        for sgn,off in ((1,0.0),(-1,3.0)):
            xs=np.arange(x0+2+off,x1,6.0); last=x0
            for x in xs:
                a=(w/2,w/2+T) if sgn>0 else (-w/2-T,-w/2); B.append(box(last,x,a[0],a[1],0,h)); last=x+1.0
                c=(w/2+0.12,w/2+T) if sgn>0 else (-w/2-T,-w/2-0.12); B.append(box(x,x+1.0,c[0],c[1],0,h)); B.append(box(x,x+1.0,min(a),max(a),2.1,h))
            B.append(box(last,x1,a[0],a[1],0,h))
    B+=[box(x0-T,x0,-w,w,0,h), box(x1,x1+T,-w,w,0,h)]
    return np.array(B)
