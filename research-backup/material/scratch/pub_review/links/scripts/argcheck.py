"""Every `realtime/run.sh ...` and `python -m realtime....` command of the documents: parse it with the program's own argparse, stopping right after parsing."""
import sys, os, re, shlex, subprocess, json
R='/tmp/claude-0/s/952302915169/scratchpad/pub_review/links'
CAND=R+'/cand'; PY='/home/user/venvs/rt/bin/python'
WRAP=r'''
import sys, argparse, runpy
sys.path.insert(0, ".")
class Parsed(SystemExit): pass
real = argparse.ArgumentParser.parse_args
def parse(self, args=None, namespace=None):
    ns = real(self, args, namespace)
    print("PARSED", {k: v for k, v in vars(ns).items() if not callable(v)})
    raise Parsed(0)
argparse.ArgumentParser.parse_args = parse
m = sys.argv[1]; sys.argv = sys.argv[1:]
runpy.run_module(m, run_name="__main__", alter_sys=True)
'''
def check(module, args):
    r = subprocess.run(['nice','-n','15',PY,'-c',WRAP,module,*args],cwd=CAND,capture_output=True,text=True,timeout=60,env={**os.environ,'PYTHONDONTWRITEBYTECODE':'1','OMP_NUM_THREADS':'1'})
    o = (r.stdout+r.stderr).strip().split('\n')
    return ('PARSED' in r.stdout, o[-1][:260])
def expand(cmd):
    cmd=re.sub(r'<[^<>\n]*>', lambda m:'X', cmd)
    cmd=cmd.replace('"$G1_DDS_PYTHON"','/usr/bin/true').replace('$(date +%m%d_%H%M)','D').replace('$out','X').replace('$PY','python').replace('~/','/h/')
    return cmd
APP={'run','control','mapping','camera','status','arm','disarm','cancel','goto','explore','find','save','record','play','info'}
docs=sys.argv[1:]
import pathlib
seen=set(); n=bad=0
for f in docs:
    t=pathlib.Path('/home/user/wt/main',f).read_text(encoding='utf-8')
    cands=[]
    # fenced blocks
    L=t.split('\n'); inside=False; i=0
    while i<len(L):
        if re.match(r'\s*```',L[i]): inside=not inside; i+=1; continue
        if inside:
            l=L[i]; k=i
            while l.rstrip().endswith('\\') and i+1<len(L): i+=1; l=l.rstrip()[:-1]+' '+L[i].strip()
            cands.append((k+1,l))
        i+=1
    for i,l in enumerate(t.split('\n'),1):
        for m in re.finditer(r'`([^`]+)`',l):
            if re.search(r'run\.sh|python -(I -)?m realtime',m.group(1)): cands.append((i,m.group(1)))
    for ln,l in cands:
        l=re.sub(r'\s#.*$','',l)
        for part in re.split(r'&&|;|\s&\s*$|\|\|',l):
            part=part.strip().rstrip('&').strip()
            m=re.search(r'(?:bash )?(?:realtime/)?run\.sh\s+(.*)$',part)
            m2=re.search(r'python3?(?: -I)? -m (realtime\.[\w.]+)\s*(.*)$',part)
            if m and 'lidar/run.sh' not in part and (part.startswith(('bash realtime/','run.sh','realtime/run.sh'))):
                a=expand(m.group(1))
                try: w=shlex.split(a)
                except ValueError as e: print(f,ln,'cannot split',part); continue
                if not w: continue
                c,rest=w[0],w[1:]
                if c in ('setup','build','sim-assets','test','help'): continue
                if c=='sim': mod,args='realtime.runtime.app',['run','--sim',(rest or ['office'])[0],'--camera','forward','--viewer',*rest[1:]]
                elif c=='bench':
                    if not rest: continue
                    mod,args='realtime.benchmarks.'+rest[0],rest[1:]
                elif c=='adapter': mod,args='realtime.g1_adapter',rest
                elif c=='probe': mod,args='realtime.g1_adapter.probe',rest
                elif c in APP: mod,args='realtime.runtime.app',w
                else: print(f'{f}:{ln} UNKNOWN COMMAND {part}'); bad+=1; continue
            elif m2:
                mod=m2.group(1); args=shlex.split(expand(m2.group(2)))
            else: continue
            variants=[args]
            for j,x in enumerate(args):
                if '|' in x: variants=[args[:j]+[y]+args[j+1:] for y in x.split('|')]
            for v in variants:
                key=(mod,tuple(v))
                if key in seen: continue
                seen.add(key); n+=1
                ok,msg=check(mod,v)
                if not ok: bad+=1
                print(('ok   ' if ok else 'FAIL ')+f'{f}:{ln} {mod.replace("realtime.","")} {" ".join(v)}'+('' if ok else '\n       '+msg))
print('checked',n,'failed',bad)
