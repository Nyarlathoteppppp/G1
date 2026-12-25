#!/usr/bin/env python3
"""arXiv search helper: tries export API with backoff, falls back to arxiv.org/search HTML.
usage: ax.py "<query in arXiv API syntax>" [max] [--abs]
"""
import sys, urllib.parse, urllib.request, time, hashlib, os, re, html, xml.etree.ElementTree as ET
ROOT='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/cache'
def get(url, tries=5, wait=8):
    k=os.path.join(ROOT, hashlib.sha1(url.encode()).hexdigest())
    if os.path.exists(k): return open(k,encoding='utf-8').read()
    err=None
    for i in range(tries):
        try:
            req=urllib.request.Request(url, headers={'User-Agent':'Mozilla/5.0 (X11; Linux x86_64) research-client'})
            with urllib.request.urlopen(req, timeout=60) as r:
                t=r.read().decode('utf-8','replace')
            if 'Rate exceeded' in t[:200]: raise RuntimeError('rate')
            open(k,'w',encoding='utf-8').write(t)
            return t
        except Exception as e:
            err=e; time.sleep(wait*(i+1))
    raise SystemExit('FAILED %s: %s'%(url,err))
def main():
    q=sys.argv[1]; n=int(sys.argv[2]) if len(sys.argv)>2 and sys.argv[2].isdigit() else 15
    showabs='--abs' in sys.argv
    sort='&sortBy=submittedDate&sortOrder=descending' if '--new' in sys.argv else '&sortBy=relevance&sortOrder=descending'
    url='https://export.arxiv.org/api/query?search_query='+urllib.parse.quote(q)+'&start=0&max_results=%d'%n+sort
    t=get(url)
    ns={'a':'http://www.w3.org/2005/Atom'}
    root=ET.fromstring(t)
    es=root.findall('a:entry',ns)
    print('## %d results for %s'%(len(es),q))
    for e in es:
        i=e.find('a:id',ns).text.split('/abs/')[-1]
        d=e.find('a:published',ns).text[:10]
        ti=re.sub(r'\s+',' ',e.find('a:title',ns).text)
        s=re.sub(r'\s+',' ',e.find('a:summary',ns).text)
        print('- [%s] %s | %s'%(d,i,ti))
        if showabs: print('    ',s[:1400])
main()
