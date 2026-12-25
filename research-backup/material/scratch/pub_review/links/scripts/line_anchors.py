import json, re, os
refs = json.load(open('/tmp/claude-0/s/952302915169/scratchpad/pub_review/links/refs.json'))
R='/home/user/wt/main/'
for f, w, k, url in refs:
    m = re.match(r'(?!https?:)(.*)#L(\d+)(?:-L?(\d+))?$', url)
    if m:
        p = os.path.normpath(os.path.join(R, os.path.dirname(f), m.group(1)))
        L = open(p, encoding='utf-8').read().split('\n')
        n = int(m.group(2))
        print(f, w, url, '=>', repr(L[n-1][:130]) if n <= len(L) else 'BEYOND END')
