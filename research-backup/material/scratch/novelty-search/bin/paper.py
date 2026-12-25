#!/usr/bin/env python3
"""Fetch arXiv paper: abstract page + full HTML (or PDF->text) into html/<id>.txt
usage: paper.py ID [ID...]   -> prints title/date/abstract, saves full text path & size
"""
import sys, urllib.request, time, os, re, html, subprocess
ROOT='/tmp/claude-0/s/952302915169/scratchpad/novelty-search/html'
def get(url, tries=3, wait=5, binary=False):
    err=None
    for i in range(tries):
        try:
            req=urllib.request.Request(url, headers={'User-Agent':'Mozilla/5.0 (X11; Linux x86_64) research-client'})
            with urllib.request.urlopen(req, timeout=90) as r:
                b=r.read()
            return b if binary else b.decode('utf-8','replace')
        except urllib.error.HTTPError as e:
            if e.code==404: return None
            err=e; time.sleep(wait*(i+1))
        except Exception as e:
            err=e; time.sleep(wait*(i+1))
    print('   fetch failed',url,err); return None
def strip(t):
    t=re.sub(r'<(script|style)[^>]*>.*?</\1>',' ',t,flags=re.S)
    # keep latex alttext for math
    t=re.sub(r'<math[^>]*alttext="([^"]*)"[^>]*>.*?</math>',lambda m:' $'+html.unescape(m.group(1))+'$ ',t,flags=re.S)
    t=re.sub(r'<(h[1-6])[^>]*>','\n\n### ',t); t=re.sub(r'</h[1-6]>','\n',t)
    t=re.sub(r'<(p|div|li|tr|section|figcaption|br)[^>]*>','\n',t)
    t=re.sub(r'<t[dh][^>]*>',' | ',t)
    t=html.unescape(re.sub(r'<[^>]+>','',t))
    t=re.sub(r'[ \t\r]+',' ',t); t=re.sub(r'\n\s*\n+','\n\n',t)
    return t
for pid in sys.argv[1:]:
    if pid.startswith('--'): continue
    base=re.sub(r'v\d+$','',pid)
    p=os.path.join(ROOT,base.replace('/','_')+'.txt'); ap=os.path.join(ROOT,base.replace('/','_')+'.abs')
    if not os.path.exists(ap):
        a=get('https://arxiv.org/abs/'+base)
        if not a: print('##',pid,'abs not found'); continue
        ti=re.search(r'<meta name="citation_title" content="([^"]*)"',a); dt=re.search(r'<meta name="citation_date" content="([^"]*)"',a)
        ab=re.search(r'<meta name="citation_abstract" content="([^"]*)"',a,re.S)
        au=re.findall(r'<meta name="citation_author" content="([^"]*)"',a)
        cm=re.search(r'<td class="tablecell comments[^>]*>(.*?)</td>',a,re.S)
        s='TITLE: %s\nDATE: %s\nAUTHORS: %s\nCOMMENTS: %s\nABS: %s\n'%(html.unescape(ti.group(1)) if ti else '?',dt.group(1) if dt else '?','; '.join(html.unescape(x) for x in au[:4])+(' et al.' if len(au)>4 else ''),re.sub(r'<[^>]+>','',html.unescape(cm.group(1))).strip() if cm else '',re.sub(r'\s+',' ',html.unescape(ab.group(1))) if ab else '?')
        open(ap,'w').write(s)
    print('##',pid); print(open(ap).read())
    if '--abs' in sys.argv: continue
    if not os.path.exists(p):
        t=get('https://arxiv.org/html/'+base)
        if t and len(t)>20000 and 'No HTML for' not in t[:5000]:
            open(p,'w').write(strip(t))
        else:
            b=get('https://arxiv.org/pdf/'+base,binary=True)
            if b:
                pp=os.path.join(ROOT,base.replace('/','_')+'.pdf'); open(pp,'wb').write(b)
                r=subprocess.run(['pdftotext','-layout',pp,p],capture_output=True,text=True)
                if r.returncode!=0: print('   pdftotext failed',r.stderr[:200])
    if os.path.exists(p): print('   FULLTEXT',p,os.path.getsize(p),'bytes')
    time.sleep(1)
