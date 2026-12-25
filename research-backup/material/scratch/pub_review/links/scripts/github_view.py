"""Reads GitHub's own rendering of the files on the research branch and compares anchors, bold text and struck text with my rendering."""
import sys, os, re, json, subprocess, time, urllib.parse
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'; OUT='/tmp/claude-0/s/952302915169/scratchpad/pub_review/links/dl/gh'; os.makedirs(OUT,exist_ok=True)
def same(f):
    a=subprocess.run(['git','-C','/home/user/G1','rev-parse',f'origin/claude/g1-realtime-navigation:{f}'],capture_output=True,text=True).stdout.strip()
    b=subprocess.run(['git','-C',R,'hash-object',f],capture_output=True,text=True).stdout.strip()
    return a==b
for f in [x for x in git_files(R) if x.endswith('.md')]:
    p=os.path.join(OUT,f.replace('/','__')+'.html')
    if not os.path.exists(p):
        u='https://github.com/Nyarlathoteppppp/G1/blob/claude/g1-realtime-navigation/'+urllib.parse.quote(f)
        r=subprocess.run(['curl','-sS','-L','-m','60','-o',p,'-w','%{http_code}',u],capture_output=True,text=True); time.sleep(0.5)
        if r.stdout!='200': print(f,'HTTP',r.stdout,r.stderr[:100]); os.path.exists(p) and os.remove(p); continue
    h=open(p,encoding='utf-8').read()
    m=re.search(r'<script type="application/json" data-target="react-app.embeddedData">(.*?)</script>',h,re.S)
    rich=None
    if m:
        def walk(o):
            if isinstance(o,dict):
                if isinstance(o.get('richText'),str): return o['richText']
                for v in o.values():
                    q=walk(v)
                    if q: return q
            if isinstance(o,list):
                for v in o:
                    q=walk(v)
                    if q: return q
        rich=walk(json.loads(m.group(1)))
    if not rich:
        s=BeautifulSoup(h,'lxml'); a=s.find('article'); rich=str(a) if a else None
    if not rich: print(f,'no rendering found'); continue
    s=BeautifulSoup(rich,'lxml')
    ids=[x['id'][13:] for x in s.find_all(id=re.compile('^user-content-')) if not x['id'].startswith('user-content-fn')]
    hs=[ (x.get('href') or '')[1:] for x in s.select('a.anchor')]
    mine=[x[3] for x in Doc(f,open(os.path.join(R,f),encoding='utf-8').read()).heads]
    t=BeautifulSoup(rich,'lxml')
    for c in t.find_all(['code','pre']): c.decompose()
    lit=len(re.findall(r'\*\*',t.get_text()))
    maths=len(s.find_all('math-renderer')); dels=[d.get_text()[:40] for d in s.find_all('del')]
    print(f, 'same' if same(f) else 'differs', '| headings GitHub',len(hs),'mine',len(mine),'equal',[urllib.parse.unquote(x) for x in hs]==mine,'| literal **',lit,'| math',maths,'| del',dels)
    if [urllib.parse.unquote(x) for x in hs]!=mine:
        for a,b in zip(hs,mine):
            if urllib.parse.unquote(a)!=b: print('     ',urllib.parse.unquote(a),'<>',b); break
