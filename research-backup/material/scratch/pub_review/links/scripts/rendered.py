"""Renders every Markdown file the way GitHub does and looks for markup that did not become markup."""
import sys, os, re
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
bad=0
for f in git_files(R):
    if not f.endswith('.md'): continue
    t=open(os.path.join(R,f),encoding='utf-8').read()
    d=Doc(f,t)
    s=d.soup
    # visible text without code
    for c in s.find_all(['code','pre']): c.replace_with('\u0001')
    for el in s.find_all(['p','li','td','th','h1','h2','h3','h4','h5','h6','summary','blockquote']):
        if el.name in ('li','blockquote') and el.find(['p','li','table']): continue
        x=el.get_text()
        for pat,what in ((r'\*\*','literal **'),(r'(?<![\w*])\*(?=\S)[^*\n]{1,80}(?<=\S)\*(?![\w*])','literal *...*'),(r'\]\(','literal ]('),(r'(?<!\u0001)`','literal backtick'),(r'\[[ xX]\] ','checkbox')):
            m=re.search(pat,x)
            if m and what!='checkbox':
                sp=el.get('data-sourcepos') or (el.find_parent(attrs={'data-sourcepos':True}) or {}).get('data-sourcepos')
                print(f'{f} {sp} {what}: ...{x[max(0,m.start()-30):m.end()+40]!r}'); bad+=1
    # tables: rows with a different number of cells in the source
    lines=t.split('\n'); fence=False
    i=0
    while i<len(lines):
        if re.match(r'\s*(```|~~~)',lines[i]): fence=not fence
        if not fence and re.match(r'^\s*\|?\s*:?-{3,}:?\s*(\|\s*:?-{3,}:?\s*)+\|?\s*$',lines[i]) and i>0:
            def n(l):
                l=re.sub(r'\\\|','',l.strip()); l=re.sub(r'^\||\|$','',l); return l.count('|')+1
            w=n(lines[i])
            j=i+1
            if n(lines[i-1])!=w: print(f'{f}:{i} header has {n(lines[i-1])} cells, delimiter {w}'); bad+=1
            while j<len(lines) and '|' in lines[j] and lines[j].strip():
                if n(lines[j])!=w: print(f'{f}:{j+1} row has {n(lines[j])} cells instead of {w}: {lines[j][:120]}'); bad+=1
                j+=1
            i=j; continue
        i+=1
    # pipe rows which did not become a table
    for p in s.find_all('p'):
        if re.search(r'^\|.*\|',p.get_text(),re.M): print(f'{f} {p.get("data-sourcepos")} table not rendered: {p.get_text()[:100]!r}'); bad+=1
    if fence: print(f'{f}: unclosed code fence'); bad+=1
print('problems',bad)
