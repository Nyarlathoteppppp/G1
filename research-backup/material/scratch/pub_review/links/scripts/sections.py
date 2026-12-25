"""Checks 'X.md 第 N 节' references against the numbered headings of the target, and '第 N 节' inside the same document."""
import sys, os, re, posixpath
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
fs=git_files(R)
docs={f:Doc(f,open(os.path.join(R,f),encoding='utf-8').read()) for f in fs if f.endswith('.md')}
nums={f:{m.group(1) for h in d.heads if (m:=re.match(r'(\d+(?:\.\d+)*)[\.\s　、]',h[2]+' '))} for f,d in docs.items()}
byname={}
for f in docs: byname.setdefault(posixpath.basename(f),[]).append(f)
pat=re.compile(r'第\s*([0-9][0-9\.、和与,， –-]*)\s*节|§\s*([0-9.]+)')
for f in fs:
    p=os.path.join(R,f)
    try: t=open(p,encoding='utf-8').read()
    except UnicodeDecodeError: continue
    for i,l in enumerate(t.split('\n'),1):
        for m in pat.finditer(l):
            before=l[max(0,m.start()-170):m.start()]
            # last .md mention before
            mm=list(re.finditer(r'([\w\-./一-龥]+\.md)',before))
            ns=[x for x in re.split(r'[、和与,，\s]+',(m.group(1) or m.group(2)).strip()) if x]
            print(f'{f}:{i}', ns, '| before:', before[-70:].replace('\n',' '), '| last md:', mm[-1].group(1) if mm else None)
