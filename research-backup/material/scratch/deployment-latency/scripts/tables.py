import sys, re
from html.parser import HTMLParser
class P(HTMLParser):
    def __init__(s):
        super().__init__(); s.rows=[]; s.cur=None; s.cell=None; s.h=''; s.inh=False
    def handle_starttag(s,t,a):
        if t in ('h1','h2','h3','h4'): s.inh=True; s.h=''
        if t=='table': print_queue.append(('H',s.h.strip()))
        if t=='tr': s.cur=[]
        if t in('td','th'): s.cell=''
    def handle_endtag(s,t):
        if t in ('h1','h2','h3','h4'): s.inh=False
        if t in('td','th') and s.cell is not None and s.cur is not None: s.cur.append(re.sub(r'\s+',' ',s.cell).strip()); s.cell=None
        if t=='tr' and s.cur is not None: print_queue.append(('R',s.cur)); s.cur=None
    def handle_data(s,d):
        if s.inh: s.h+=d
        if s.cell is not None: s.cell+=d
print_queue=[]
p=P(); p.feed(open(sys.argv[1],encoding='utf-8',errors='replace').read())
pat=re.compile(sys.argv[2]) if len(sys.argv)>2 else None
first=False
for k,v in print_queue:
    if k=='H': print('\n###',v); first=True
    else:
        line=' | '.join(v)
        if first or pat is None or pat.search(line): print(line)
        first=False
