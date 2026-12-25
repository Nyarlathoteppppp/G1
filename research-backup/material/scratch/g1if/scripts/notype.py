"""run a script with cyclonedds 11.x patched so that topics carry NO XTypes information; usage: notype.py script args..."""
import sys, runpy
from cyclonedds.idl import _main
_main.IDL._populate_xt = _main.IDL._populate_xt if hasattr(_main.IDL, "_populate_xt") else None
def empty(self):
    self._xt_data = (True, True); self._xt_bytedata = (None, None)
for n in dir(_main.IDL):
    f = getattr(_main.IDL, n)
    if callable(f) and getattr(f, "__code__", None) and "XTBuilder" in f.__code__.co_names + f.__code__.co_varnames: print("patching", n); setattr(_main.IDL, n, empty)
sys.argv = sys.argv[1:]; runpy.run_path(sys.argv[0], run_name="__main__")
