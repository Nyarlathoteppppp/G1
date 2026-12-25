import json, sys, collections, math
h = json.load(open(sys.argv[1]))
meta = h.pop('__metadata__')
for k, v in meta.items():
    print('META', k, v[:6000])
groups = collections.OrderedDict()
SZ = {'F32':4,'BF16':2,'F16':2,'I64':8,'I32':4}
def grp(name):
    if name.startswith('model.visual.'): return 'visual'
    if name.startswith('model.language_model.embed'): return 'embed_tokens'
    if name.startswith('model.language_model.'): return 'language_backbone'
    if name.startswith('lm_head'): return 'lm_head'
    p = name.split('.')
    return '.'.join(p[:5]) if len(p) > 5 else '.'.join(p[:3])
tot = 0
for n, t in h.items():
    c = math.prod(t['shape']); b = c * SZ[t['dtype']]
    g = groups.setdefault(grp(n), collections.Counter())
    g['params'] += c; g['bytes'] += b; g[t['dtype']] += c
    tot += b
for g, c in groups.items():
    print(f"{g:70s} params={c['params']/1e6:10.3f}M bytes={c['bytes']/2**20:10.1f}MiB  " + ' '.join(f"{k}={v/1e6:.2f}M" for k, v in c.items() if k not in ('params','bytes')))
print('total bytes', tot, tot/2**30, 'GiB')
