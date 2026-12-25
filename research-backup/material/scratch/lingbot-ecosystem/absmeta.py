import re,sys,html
for p in sys.argv[1:]:
    t=open(p,encoding='utf-8',errors='replace').read()
    def g(pat,flags=re.S):
        m=re.search(pat,t,flags); return html.unescape(re.sub(r'<[^>]+>','',m.group(1))).strip() if m else None
    print('=====',p)
    print('title:',g(r'<h1 class="title mathjax">(.*?)</h1>'))
    print('authors:',g(r'<div class="authors">(.*?)</div>'))
    print('dateline:',g(r'<div class="dateline">(.*?)</div>'))
    print('comments:',g(r'<td class="tablecell comments mathjax">(.*?)</td>'))
    print('subjects:',g(r'<td class="tablecell subjects">(.*?)</td>'))
    print('history:',g(r'<div class="submission-history">(.*?)</div>'))
    print('license:',re.findall(r'href="(https?://(?:creativecommons|arxiv)\.org/licenses?[^"]*)"',t)[:2])
    print('abstract:',g(r'<blockquote class="abstract mathjax">(.*?)</blockquote>'))
