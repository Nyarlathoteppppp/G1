import sys,re,html
from html.parser import HTMLParser
class P(HTMLParser):
    def __init__(s):
        super().__init__(); s.out=[]; s.skip=0
    def handle_starttag(s,t,a):
        if t in('script','style','noscript','svg'): s.skip+=1
        if t in('p','div','br','li','h1','h2','h3','h4','h5','tr','section','td','th','figcaption'): s.out.append('\n')
        d=dict(a)
        if t in('img','video','source') : s.out.append(' [%s src=%s alt=%s] '%(t,(d.get('src') or '')[:160],(d.get('alt') or '')[:160]))
        if t=='a' and d.get('href'): s.out.append(' <%s> '%d['href'][:200])
    def handle_endtag(s,t):
        if t in('script','style','noscript','svg') and s.skip: s.skip-=1
    def handle_data(s,d):
        if not s.skip: s.out.append(d)
t=open(sys.argv[1],encoding='utf-8',errors='replace').read()
p=P(); p.feed(t)
x=''.join(p.out); x=re.sub(r'[ \t\xa0]+',' ',x); x=re.sub(r'\n\s*\n+','\n',x)
print(x)
