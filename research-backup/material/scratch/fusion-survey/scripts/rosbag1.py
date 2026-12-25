"""Minimal ROS1 bag v2 reader (sequential, no ROS). Only what this survey needs."""
import struct, bz2
try:
    import lz4.frame as lz4f
except Exception:
    lz4f = None
def _hdr(b):
    d={};i=0
    while i<len(b):
        n=struct.unpack_from('<I',b,i)[0];i+=4
        k,_,v=b[i:i+n].partition(b'=');d[k.decode()]=v;i+=n
    return d
def records(buf):
    i=0;n=len(buf)
    while i+8<=n:
        hl=struct.unpack_from('<I',buf,i)[0]
        if i+4+hl+4>n:return
        h=_hdr(buf[i+4:i+4+hl]);j=i+4+hl
        dl=struct.unpack_from('<I',buf,j)[0]
        if j+4+dl>n:return
        yield h,buf[j+4:j+4+dl];i=j+4+dl
def read(path,topics=None):
    f=open(path,'rb');assert f.readline().startswith(b'#ROSBAG V2.0')
    conn={}
    while True:
        a=f.read(4)
        if len(a)<4:return
        hl=struct.unpack('<I',a)[0];h=_hdr(f.read(hl));dl=struct.unpack('<I',f.read(4))[0]
        op=h['op'][0]
        if op!=5:
            data=f.read(dl)
            if op==7:
                c=struct.unpack('<I',h['conn'])[0];conn[c]=(h['topic'].decode(),_hdr(data)['type'].decode())
            continue
        data=f.read(dl)
        comp=h['compression']
        if comp==b'bz2':data=bz2.decompress(data)
        elif comp==b'lz4':data=lz4f.decompress(data)
        for hh,dd in records(data):
            o=hh['op'][0]
            if o==7:
                c=struct.unpack('<I',hh['conn'])[0];conn[c]=(hh['topic'].decode(),_hdr(dd)['type'].decode())
            elif o==2:
                c=struct.unpack('<I',hh['conn'])[0];t=struct.unpack('<II',hh['time'])
                tp=conn[c]
                if topics is None or tp[0] in topics: yield tp[0],tp[1],t[0]+t[1]*1e-9,dd
def header(b,i=0):
    seq,s,ns=struct.unpack_from('<III',b,i);n=struct.unpack_from('<I',b,i+12)[0]
    return s+ns*1e-9,b[i+16:i+16+n].decode(errors='ignore'),i+16+n
def imu(b):
    t,fr,i=header(b)
    q=struct.unpack_from('<4d',b,i);i+=32+72
    w=struct.unpack_from('<3d',b,i);i+=24+72
    a=struct.unpack_from('<3d',b,i)
    return t,w,a
def livox_custom(b):
    import numpy as np
    t,fr,i=header(b)
    timebase,n,lid=struct.unpack_from('<QIB',b,i);i+=13+3
    m=struct.unpack_from('<I',b,i)[0];i+=4
    dt=np.dtype([('offset_time','<u4'),('x','<f4'),('y','<f4'),('z','<f4'),('reflectivity','u1'),('tag','u1'),('line','u1')])
    return t,timebase,np.frombuffer(b,dt,m,i)
def jointstate(b):
    t,fr,i=header(b)
    n=struct.unpack_from('<I',b,i)[0];i+=4;names=[]
    for _ in range(n):
        l=struct.unpack_from('<I',b,i)[0];names.append(b[i+4:i+4+l].decode());i+=4+l
    out=[]
    for _ in range(3):
        l=struct.unpack_from('<I',b,i)[0];i+=4;out.append(struct.unpack_from('<%dd'%l,b,i));i+=8*l
    return t,names,out
