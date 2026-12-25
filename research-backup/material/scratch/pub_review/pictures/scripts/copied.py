import os, re, sys, time, collections
cand='/home/user/wt/main'
files=[l.strip() for l in open('/tmp/claude-0/s/952302915169/scratchpad/pub_review/pictures/new_files.txt')]
files=[f for f in files if f.endswith(('.py','.cpp','.hpp','.html','.sh','.txt'))]
norm=lambda s: re.sub(r'\s+','',s)
idx=collections.defaultdict(set)
for f in files:
    for l in open(os.path.join(cand,f),errors='ignore'):
        n=norm(l)
        if len(n)>=28 and not n.startswith(('import','from','#include','//---','#---')): idx[n].add(f)
print(len(files),'files',len(idx),'distinct lines')
t0=time.time(); hits=collections.Counter(); ex=collections.defaultdict(list); nf=0
roots=['/home/user/robbyant']+['/home/user/ref/'+d for d in ('unitreerobotics','hku-mars','livox-sdk','koide3','prbonn','robbyant-research','vectr-ucla','sjtuyinjie','uestc-icsp','leggedrobotics','gisbi-kim','limhyungtae','jixingao','zijiechenrobotics','gaoxiang12','eclipse-cyclonedds','ros2','tixiaoshan','realsenseai','hucebot')]
skip={'.git','node_modules','third_party','thirdparty','build','weights','meshes','data'}
for r in roots:
    for d,ds,fs in os.walk(r):
        ds[:]=[x for x in ds if x not in skip]
        for f in fs:
            if not f.endswith(('.py','.cpp','.hpp','.h','.cc','.html','.js','.hxx')): continue
            p=os.path.join(d,f)
            try:
                if os.path.getsize(p)>400000: continue
                seen=set()
                for l in open(p,errors='ignore'):
                    n=norm(l)
                    if n in idx and n not in seen:
                        seen.add(n)
                        for c in idx[n]: hits[(c,p)]+=1; ex[(c,p)].append(l.strip()[:110])
            except OSError: continue
            nf+=1
        if time.time()-t0>70: print('time limit at',r); break
print(nf,'upstream files in %.0f s'%(time.time()-t0))
best=collections.defaultdict(list)
for (c,p),n in hits.most_common(4000): best[c].append((n,p))
for c,v in sorted(best.items(), key=lambda kv:-kv[1][0][0])[:25]:
    n,p=v[0]; print(n,c,'<->',p.replace('/home/user/','')); print('     ',ex[(c,p)][:3])
