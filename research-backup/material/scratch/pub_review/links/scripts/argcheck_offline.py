"""The same check for the offline tools in fusion/ and map2/: every command of the documents, stopped right after its options are parsed."""
import sys, os, re, shlex, subprocess, pathlib
R='/tmp/claude-0/s/952302915169/scratchpad/pub_review/links'
CAND=R+'/cand'; PY='/home/user/venvs/rt/bin/python'
WRAP=r'''
import sys, argparse, runpy
sys.path.insert(0, "%s/stubs")
real = argparse.ArgumentParser.parse_args
def parse(self, args=None, namespace=None):
    ns = real(self, args, namespace); print("PARSED"); raise SystemExit(0)
argparse.ArgumentParser.parse_args = parse
kind, m = sys.argv[1:3]; sys.argv = sys.argv[2:]
if kind == "m":
    sys.path.insert(0, "."); runpy.run_module(m, run_name="__main__", alter_sys=True)
else:
    import os; sys.path.insert(0, os.path.dirname(os.path.abspath(m))); runpy.run_path(m, run_name="__main__")
''' % R
def check(cwd,kind,m,args):
    if kind=='f' and not os.path.exists(os.path.join(cwd,m)): return False,'no such file '+m
    r=subprocess.run(['nice','-n','15',PY,'-c',WRAP,kind,m,*args],cwd=cwd,capture_output=True,text=True,timeout=60,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','OMP_NUM_THREADS':'1'})
    return 'PARSED' in r.stdout,(r.stdout+r.stderr).strip().split('\n')[-1][:250]
n=bad=0
for f in sys.argv[1:]:
    t=pathlib.Path('/home/user/wt/main',f).read_text(encoding='utf-8')
    L=t.split('\n'); inside=False; i=0; cands=[]
    while i<len(L):
        if re.match(r'\s*```',L[i]): inside=not inside; i+=1; continue
        if inside:
            l=L[i]; k=i
            while l.rstrip().endswith('\\') and i+1<len(L): i+=1; l=l.rstrip()[:-1]+' '+L[i].strip()
            cands.append((k+1,l))
        i+=1
    here=None
    for ln,l in cands:
        l=re.sub(r'(^|\s)#.*$','',l).strip()
        if not l: continue
        m=re.match(r'cd (\S+)$',l)
        base=CAND+('/map2/port' if f.startswith('map2/port') else '/map2' if f.startswith('map2') else '/fusion')
        a=l.replace('$D','field/x').replace('$PWD','P').replace('<','').replace('>','')
        try: w=shlex.split(a)
        except ValueError: print('  ?',f,ln,l[:80]); continue
        while w and re.match(r'^[A-Z_]+=',w[0]): w=w[1:]
        if not w: continue
        kind=None
        if w[:2]==['bash','run.sh']:
            r=w[2:]
            if not r or r[0] in ('setup','test'): continue
            if r[0]=='site': kind,mod,args='f','fieldkit.py',r[1:]
            elif r[0]=='example': kind,mod,args='f','example.py',r[1:]
            elif r[0]=='demo': kind,mod,args='m','demo.build',r[1:]
            elif r[0]=='-m': 
                if r[1]=='unittest' and '-p' not in r: print('  -',f'{f}:{ln}',l[:120]); continue
                if r[1]=='unittest':
                    n+=1; p=r[r.index('-p')+1]; ok=os.path.exists(os.path.join(base,'tests',p)); print('ok  ' if ok else 'FAIL',f'{f}:{ln}',l[:120]); bad+=not ok; continue
                kind,mod,args='m',r[1],r[2:]
            else: kind,mod,args='f',r[0],r[1:]
        elif w[:2]==['bash','lidar/run.sh']:
            if w[2:]==['setup']: continue
            kind,mod,args='f','lidar/map.py',w[2:]
        elif re.search(r'python(3(\.12)?)?$',w[0]):
            r=[x for x in w[1:] if x not in ('-B','-I')]
            if r[:2]==['-m','unittest']:
                n+=1; p=r[r.index('-p')+1]; ok=os.path.exists(os.path.join(base,'tests',p)); print('ok  ' if ok else 'FAIL',f'{f}:{ln}',l[:120]); bad+=not ok; continue
            if not r or r[0] in ('-m','-','-c'): print('  -',f'{f}:{ln}',l[:120]); continue
            kind,mod,args='f',r[0],r[1:]
            if not os.path.exists(os.path.join(base,mod)) and os.path.exists(os.path.join(CAND,mod)): base=CAND
        else: print('  -',f'{f}:{ln}',l[:150]); continue
        n+=1; ok,msg=check(base,kind,mod,args); bad+=not ok
        print('ok  ' if ok else 'FAIL',f'{f}:{ln}',mod,' '.join(args)[:110],'' if ok else '\n        '+msg)
print('checked',n,'failed',bad)
