#!/usr/bin/env python3
"""Semantic Scholar search w/ backoff. usage: s2.py "query" [n] [year-range] [--abs]"""
import sys, urllib.parse, urllib.request, json, time, hashlib, os
ROOT='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/cache'
q=sys.argv[1]; n=int(sys.argv[2]) if len(sys.argv)>2 and sys.argv[2].isdigit() else 15
yr=[a for a in sys.argv[2:] if '-' in a and a[0].isdigit()]
url='https://api.semanticscholar.org/graph/v1/paper/search?'+urllib.parse.urlencode({'query':q,'limit':n,'fields':'title,year,url,externalIds,abstract,venue,publicationDate',**({'year':yr[0]} if yr else {})})
k=os.path.join(ROOT,'s2_'+hashlib.sha1(url.encode()).hexdigest())
if os.path.exists(k): d=json.load(open(k))
else:
    d=None
    for i in range(8):
        try:
            with urllib.request.urlopen(urllib.request.Request(url,headers={'User-Agent':'research-client'}),timeout=40) as r: d=json.load(r)
            json.dump(d,open(k,'w')); break
        except Exception as e:
            time.sleep(4*(i+1))
    if d is None: raise SystemExit('S2 FAILED '+q)
print('## S2',q,'| total',d.get('total'))
for p in d.get('data',[]):
    ax=(p.get('externalIds') or {}).get('ArXiv')
    print('- [%s] %s | %s | %s'%(p.get('publicationDate') or p.get('year'),'arXiv:'+ax if ax else p.get('url'),p['title'],p.get('venue')))
    if '--abs' in sys.argv: print('     ',(p.get('abstract') or '')[:900])
