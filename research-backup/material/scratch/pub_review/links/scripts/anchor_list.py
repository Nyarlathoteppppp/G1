import sys, os, re, posixpath
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
R='/home/user/wt/main'
fs=git_files(R)
docs={f:Doc(f,open(os.path.join(R,f),encoding='utf-8').read()) for f in fs if f.endswith('.md')}
for f,d in docs.items():
    for a in d.soup.find_all('a'):
        h=a.get('href','')
        if '#' in h and not urlsplit(h).scheme and '#L' not in h:
            u=urlsplit(h); p=unquote(u.path); t=posixpath.normpath(posixpath.join(posixpath.dirname(f),p)) if p else f
            fr=unquote(u.fragment)
            hd=[x for x in docs[t].heads if x[3]==fr]
            print(f, d.line_of(h) or d.line_of(unquote(h)), '|', a.get_text(), '|', t, '|', hd[0][2] if hd else ('** ANCHOR NOT A HEADING' if fr in docs[t].anchors else '** MISSING'))
print()
# self test with planted errors
t=Doc('x.md','# 标题一\n\n# 标题一\n\n## 5.3 彩色地图（`cpp/src/color_map.cpp`）\n\n### **粗** 与 [链接](a.md) & <b>x</b>\n')
print([h[3] for h in t.heads])
