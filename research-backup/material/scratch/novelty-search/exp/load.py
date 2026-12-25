import json, numpy as np, os
from numcodecs import get_codec
def zarr1(path):
    """Read a small zarr v2 array (C order, chunked) without zarr dependency."""
    meta=json.load(open(os.path.join(path,'.zarray'))); shp=meta['shape']; ch=meta['chunks']; dt=np.dtype(meta['dtype'])
    cod=get_codec(meta['compressor']) if meta['compressor'] else None
    out=np.full(shp, meta.get('fill_value') or 0, dt)
    n=[int(np.ceil(s/c)) for s,c in zip(shp,ch)]
    for idx in np.ndindex(*n):
        f=os.path.join(path,'.'.join(map(str,idx)))
        if not os.path.exists(f): continue
        b=open(f,'rb').read(); b=cod.decode(b) if cod else b
        a=np.frombuffer(b,dt).reshape(ch)
        sl=tuple(slice(i*c,min((i+1)*c,s)) for i,c,s in zip(idx,ch,shp))
        out[sl]=a[tuple(slice(0,s.stop-s.start) for s in sl)]
    return out
