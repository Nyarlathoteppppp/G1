import json,sys,numpy as np
from numcodecs import get_codec
D='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp/gt/lp/livox_points/'; sys.path.insert(0,'/tmp/claude-0/s/952302915169/scratchpad/novelty-search/exp'); from load import zarr1
ts=zarr1(D+'timestamp'); valid=zarr1(D+'valid')[:,0].astype(int); z=np.load('/tmp/claude-0/s/952302915169/scratchpad/lio_full.npz'); tl=z['t']; print({k:z[k].shape for k in z.files},'median dt lio',np.median(np.diff(tl)))
m=json.load(open(D+'time/.zarray')); c=get_codec(m['compressor']); A=np.frombuffer(c.decode(open(D+'time/0.0','rb').read()) if __import__('os').path.exists(D+'time/0.0') else c.decode(open(D+'time/0.0.0','rb').read()),m['dtype']).reshape(m['chunks']); a=A[1000].reshape(m['chunks'][1],-1)[:valid[1000],0]; print('time dtype',m['dtype'],'min/max/median',a.min(),a.max(),np.median(a),'first 5',a[:5]); 
j=np.clip(np.searchsorted(tl,ts),1,len(tl)-1); j=np.where(np.abs(tl[j-1]-ts)<np.abs(tl[j]-ts),j-1,j); print('tl - ts (matched) ms: ',np.percentile((tl[j]-ts)*1e3,[5,50,95]).round(2)); print('scan stamp diffs',np.median(np.diff(ts)))
