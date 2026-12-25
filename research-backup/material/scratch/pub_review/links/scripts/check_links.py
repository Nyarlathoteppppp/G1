import sys, os, re, json, posixpath
sys.path.insert(0, os.path.dirname(__file__))
from ghmd import *
ROOT = '/home/user/wt/main'
RES = '/home/user/G1'
files = git_files(ROOT)
fileset = set(files)
dirs = set()
for f in files:
    d = posixpath.dirname(f)
    while d:
        dirs.add(d); d = posixpath.dirname(d)
res_files = set(git_files(RES, 'claude/g1-realtime-navigation'))
res_dirs = set()
for f in res_files:
    d = posixpath.dirname(f)
    while d:
        res_dirs.add(d); d = posixpath.dirname(d)
docs = {f: Doc(f, open(os.path.join(ROOT, f), encoding='utf-8').read()) for f in files if f.lower().endswith('.md')}
res_docs = {}
def res_doc(p):
    if p not in res_docs:
        res_docs[p] = Doc(p, open(os.path.join(RES, p), encoding='utf-8').read())
    return res_docs[p]
ext = {}
count = {'rel': 0, 'relanchor': 0, 'branch': 0, 'branchanchor': 0, 'ext': 0}
problems = []
allrefs = []
for f, d in docs.items():
    refs = []
    for t in d.soup.find_all('a'):
        if t.get('href') is not None: refs.append(('a', t['href'], t))
    for t in d.soup.find_all('img'):
        refs.append(('img', t.get('src', ''), t))
    for t in d.soup.find_all('source'):
        for part in t.get('srcset', '').split(','):
            refs.append(('source', part.split()[0] if part.split() else '', t))
    for kind, url, t in refs:
        where = d.line_of(unquote(url)) or d.line_of(url)
        allrefs.append((f, where, kind, url))
        u = urlsplit(url)
        if u.scheme or url.startswith('//'):
            m = re.match(r'https?://github\.com/Nyarlathoteppppp/G1(?:/(.*))?$', url)
            if m:
                rest = m.group(1) or ''
                m2 = re.match(r'(blob|tree|raw)/claude/g1-realtime-navigation(?:/(.*))?$', rest)
                if m2:
                    count['branch'] += 1
                    p = m2.group(2) or ''
                    p, _, frag = p.partition('#')
                    p = unquote(p).rstrip('/')
                    frag = unquote(frag)
                    if m2.group(1) == 'blob' and p not in res_files:
                        problems.append((f, where, url, 'branch file missing' + (' (is a directory)' if p in res_dirs else '')))
                    elif m2.group(1) == 'tree' and p and p not in res_dirs:
                        problems.append((f, where, url, 'branch dir missing' + (' (is a file)' if p in res_files else '')))
                    if frag:
                        count['branchanchor'] += 1
                        if p.endswith('.md') and p in res_files:
                            if frag not in res_doc(p).anchors:
                                problems.append((f, where, url, 'branch anchor missing'))
                        elif re.match(r'L\d+', frag):
                            n = len(open(os.path.join(RES, p), encoding='utf-8').read().split('\n'))
                            last = max(int(x) for x in re.findall(r'\d+', frag))
                            if last > n: problems.append((f, where, url, f'line beyond end ({n})'))
                    continue
                print('OWN REPO OTHER', f, where, url)
            count['ext'] += 1
            ext.setdefault(url, []).append((f, where))
            continue
        count['rel'] += 1
        path = unquote(u.path)
        frag = unquote(u.fragment)
        if path.startswith('/'):
            target = path.lstrip('/')
            print('ROOT-ABSOLUTE', f, where, url)
        elif path:
            target = posixpath.normpath(posixpath.join(posixpath.dirname(f), path))
        else:
            target = f
        target = target.rstrip('/')
        if target.startswith('..'):
            problems.append((f, where, url, 'leaves repository')); continue
        if target == '.': target = ''
        if target not in fileset and target not in dirs and target != '':
            low = {x.lower(): x for x in fileset | dirs}
            problems.append((f, where, url, 'missing' + (f' (case: {low[target.lower()]})' if target.lower() in low else '')))
            continue
        if frag:
            count['relanchor'] += 1
            if target in docs:
                if frag not in docs[target].anchors:
                    problems.append((f, where, url, 'anchor missing'))
            else:
                problems.append((f, where, url, 'anchor on non-markdown target, check by hand'))
print('markdown files', len(docs)); print(count)
print('PROBLEMS', len(problems))
for p in problems: print('  ', p)
json.dump({k: v for k, v in ext.items()}, open('/tmp/claude-0/s/952302915169/scratchpad/pub_review/links/ext.json', 'w'), ensure_ascii=False, indent=1)
json.dump(allrefs, open('/tmp/claude-0/s/952302915169/scratchpad/pub_review/links/refs.json', 'w'), ensure_ascii=False, indent=1)
# images: files in docs/images that nothing references
used = set()
for f, w, kind, url in allrefs:
    if not urlsplit(url).scheme:
        used.add(posixpath.normpath(posixpath.join(posixpath.dirname(f), unquote(urlsplit(url).path))))
print('docs/images not referenced:', [x for x in files if x.startswith('docs/images') and x not in used])
print('markdown not linked from any markdown:', [x for x in docs if x not in used])
