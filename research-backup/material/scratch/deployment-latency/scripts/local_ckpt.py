import sys, json, zipfile, pickletools, io
# Read torch zip checkpoint metadata without torch: use a restricted unpickler
import pickle, collections, math
z = zipfile.ZipFile(sys.argv[1])
names = z.namelist()
root = names[0].split('/')[0]
class Storage:
    def __init__(self, *a): self.a = a
class T:
    def __init__(self, storage, offset, size, stride, *rest):
        self.storage, self.size = storage, tuple(size)
    def __repr__(self): return f"T{self.size}:{self.storage}"
def rebuild(*a): return T(*a)
class U(pickle.Unpickler):
    def find_class(self, module, name):
        if (module, name) == ('torch._utils', '_rebuild_tensor_v2'): return rebuild
        if (module, name) == ('torch._utils', '_rebuild_parameter'): return lambda d, r, h: d
        if (module, name) == ('collections', 'OrderedDict'): return collections.OrderedDict
        if module == 'torch' and name.endswith('Storage'): return name
        raise pickle.UnpicklingError(f'blocked {module}.{name}')
    def persistent_load(self, pid): return pid[1]
obj = U(io.BytesIO(z.read(root + '/data.pkl'))).load()
head = obj.pop('head')
tot = 0
for k, v in head.items():
    n = math.prod(v.size); tot += n
    print(f"{k:60s} {v.size} {v.storage} {n}")
print('HEAD TOTAL', tot)
def clean(o):
    if isinstance(o, dict): return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)): return [clean(v) for v in o]
    if isinstance(o, T): return repr(o)
    return o if isinstance(o, (str, int, float, bool, type(None))) else repr(o)
print(json.dumps(clean(obj), indent=1, ensure_ascii=False)[:12000])
