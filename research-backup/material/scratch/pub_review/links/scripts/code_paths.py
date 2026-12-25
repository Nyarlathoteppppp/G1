import sys, os, re, posixpath
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
fs=git_files(R); allp=set(fs); base={}
for f in fs: base.setdefault(posixpath.basename(f),[]).append(f)
pat=re.compile(r'(?<![\w/])((?:[\w\-.~]+/)*[\w\-一-龥]+\.(?:py|sh|cpp|hpp|h|md|csv|toml|html|js|css|yaml|yml))\b')
for f in fs:
    if f.endswith('.md') or not f.startswith(('realtime/','docs/figures/','NOTICE','.gitignore','README')): continue
    try: t=open(os.path.join(R,f),encoding='utf-8').read()
    except UnicodeDecodeError: continue
    for i,l in enumerate(t.split('\n'),1):
        for m in pat.finditer(l):
            q=m.group(1)
            if posixpath.basename(q) in base:
                if '/' not in q: continue
                c=[q]+[posixpath.normpath(posixpath.join(b,q)) for b in (posixpath.dirname(f),'realtime','realtime/cpp','realtime/cpp/src','.')]
                if any(x in allp for x in c): continue
            print(f'{f}:{i}: {q}   | {l.strip()[:150]}')
