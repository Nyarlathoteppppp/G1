import pickle, cv2, numpy as np, glob
rows=pickle.load(open('/tmp/claude-0/s/952302915169/scratchpad/crops.pkl','rb')); fs=sorted(glob.glob('/home/user/work/semantic_memory/out/views/*'))
print(len(fs),fs[0]); tiles=[]
for q,p,s,i,b in rows:
    f=[x for x in fs if int(''.join(ch for ch in x.split('/')[-1] if ch.isdigit()))==i] or [fs[i]]
    im=cv2.imread(f[0]); x0,y0,x1,y1=[int(v) for v in b]; cv2.rectangle(im,(x0,y0),(x1,y1),(0,255,0),2)
    cv2.putText(im,f'{q[:22]} {s:.2f}',(6,22),0,0.6,(0,0,255),2); tiles.append(cv2.resize(im,(480,360)))
rowsim=[np.hstack(tiles[k:k+3]) for k in range(0,len(tiles),3)]
cv2.imwrite('/tmp/claude-0/s/952302915169/scratchpad/crops.jpg',np.vstack(rowsim))
