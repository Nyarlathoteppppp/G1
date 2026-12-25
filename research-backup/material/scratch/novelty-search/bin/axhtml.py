#!/usr/bin/env python3
"""arxiv.org/search HTML search. usage: axhtml.py "free text query" [n] [--abs] [--new]"""
import sys, urllib.parse, urllib.request, time, hashlib, os, re, html
ROOT='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/cache'
def get(url, tries=4, wait=6):
    k=os.path.join(ROOT, hashlib.sha1(url.encode()).hexdigest())
    if os.path.exists(k): return open(k,encoding='utf-8').read()
    err=None
    for i in range(tries):
        try:
            req=urllib.request.Request(url, headers={'User-Agent':'Mozilla/5.0 (X11; Linux x86_64) research-client'})
            with urllib.request.urlopen(req, timeout=60) as r:
                t=r.read().decode('utf-8','replace')
            open(k,'w',encoding='utf-8').write(t); return t
        except Exception as e:
            err=e; time.sleep(wait*(i+1))
    raise SystemExit('FAILED %s: %s'%(url,err))
q=sys.argv[1]; n=int(sys.argv[2]) if len(sys.argv)>2 and sys.argv[2].isdigit() else 25
order='-announced_date_first' if '--new' in sys.argv else ''
size=25 if n<=25 else 50
field='all'
for a in sys.argv:
    if a.startswith('--field='): field=a.split('=')[1]
url='https://arxiv.org/search/?'+urllib.parse.urlencode({'query':q,'searchtype':field,'abstracts':'show','order':order,'size':size})
t=get(url)
tot=re.search(r'Showing.*?results? for',t,re.S)
print('##', q, '|', re.sub(r'\s+',' ',re.sub('<[^>]+>','',tot.group(0))) if tot else 'no-results-header')
items=re.findall(r'<li class="arxiv-result">(.*?)</li>',t,re.S)
for it in items[:n]:
    i=re.search(r'arxiv.org/abs/([^"]+)"',it).group(1)
    ti=re.sub(r'\s+',' ',html.unescape(re.sub('<[^>]+>','',re.search(r'<p class="title is-5 mathjax">(.*?)</p>',it,re.S).group(1)))).strip()
    ab=re.search(r'<span class="abstract-full[^>]*>(.*?)</span>',it,re.S)
    ab=re.sub(r'\s+',' ',html.unescape(re.sub('<[^>]+>','',ab.group(1)))).strip() if ab else ''
    d=re.search(r'Submitted</span>\s*([^;<]+)',it)
    d=d.group(1).strip() if d else ''
    print('- [%s] %s | %s'%(d,i,ti))
    if '--abs' in sys.argv: print('     ',ab[:1500])
