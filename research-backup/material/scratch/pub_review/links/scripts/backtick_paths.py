"""Paths in backticks in Markdown: does such a file or directory exist in the candidate (repo root, document dir, realtime/, fusion/, ...)?"""
import sys, os, re, posixpath
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
fs=git_files(R); allp=set(fs)
for f in fs:
    p=posixpath.dirname(f)
    while p: allp.add(p); p=posixpath.dirname(p)
bases={}
for f in fs: bases.setdefault(posixpath.basename(f),[]).append(f)
ext=r'(?:py|sh|cpp|hpp|h|md|csv|json|toml|html|txt|yaml|yml|npz|npy|css|js|command|template|xml|urdf|webp|svg|png|wasm|cff)'
pat=re.compile(r'(?<![\w./~$-])((?:[\w\-.一-龥]+/)*[\w\-一-龥]+\.'+ext+r')(?:[:#]L?(\d+)(?:[-–]L?(\d+))?)?(?![\w/])')
dirpat=re.compile(r'(?<![\w./~$<-])((?:[\w\-.]+/)+)(?![\w])')
seen={}
for f in fs:
    if not f.endswith('.md'): continue
    d=Doc(f,open(os.path.join(R,f),encoding='utf-8').read())
    for el in d.soup.find_all(['code']):
        t=el.get_text()
        for m in list(pat.finditer(t))+list(dirpat.finditer(t)):
            q=m.group(1).rstrip('/')
            cands=[q]+[posixpath.normpath(posixpath.join(b,q)) for b in (posixpath.dirname(f),'realtime','fusion','realtime/cpp','map2','map2/port','realtime/cpp/src','realtime/tests','fusion/lidar')]
            if any(c in allp for c in cands): continue
            if posixpath.basename(q) in bases and '/' not in q: continue
            sp=None
            for a in [el]+list(el.parents):
                if a.get and a.get('data-sourcepos'): sp=a['data-sourcepos']; break
            seen.setdefault((f,q),[]).append(sp)
for (f,q),v in sorted(seen.items()): print(f'{f}: {q}  {v[:3]}')
