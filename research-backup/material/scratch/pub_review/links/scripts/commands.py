import sys, os, re
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
for f in git_files(R):
    if not f.endswith('.md'): continue
    d=Doc(f,open(os.path.join(R,f),encoding='utf-8').read())
    for pre in d.soup.find_all('pre'):
        code=pre.find('code')
        lang=(pre.get('lang') or (code.get('class') if code else None))
        if lang in ('python','mermaid','text','toml','json','html','csv'): continue
        print(f'### {f} {pre.get("data-sourcepos")} lang={lang}')
        print(pre.get_text())
