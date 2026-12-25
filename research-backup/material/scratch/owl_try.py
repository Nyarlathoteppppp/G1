import sys, time
sys.path.insert(0,'/home/user/G1')
import cv2, numpy as np
from realtime.vision.open_vocabulary import Owlv2
Q=["orange racing car with the number 6 on its side","black Range Rover off-road vehicle","yellow car parked next to a black off-road vehicle","red motorcycle","enclosed motorcycle with a white, blue and green body","white open-wheel race car on a metal floor plate","yellow surveying tripod","tall wheel with thin metal spokes","silver Porsche sports car","red bench","refrigerator","swimming pool"]
m=Owlv2('/home/user/work/detectors/owlv2-b16',threads=2)
t=time.perf_counter(); q=m.texts(Q); print('text',round(time.perf_counter()-t,2),'s',q.shape)
for i in map(int,sys.argv[1:]):
    im=cv2.imread(f'/home/user/work/semantic_memory/out/views/{i:04d}.png')
    t=time.perf_counter(); d=m.detect(im); dt=time.perf_counter()-t
    s=d.scores(q); print(i,len(d),'boxes',round(dt,2),'s', 'objectness',np.round(d.objectness[:5],2))
    for k in np.argsort(-s.max(0))[:4]:
        j=int(s[:,k].argmax()); print('   ',round(float(s[j,k]),3),Q[k],np.round(d.boxes[j]).astype(int))
        x=d.boxes[j].astype(int); cv2.rectangle(im,(x[0],x[1]),(x[2],x[3]),(0,255,0),2); cv2.putText(im,f'{Q[k][:22]} {s[j,k]:.2f}',(x[0]+2,x[1]+14),0,0.45,(0,255,0),1)
    cv2.imwrite(f'{sys.argv[0][:-3]}_{i}.jpg',im)
