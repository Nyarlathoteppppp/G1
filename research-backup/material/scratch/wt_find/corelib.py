"""Imports realtime with another build of the core: `import corelib; corelib.use(path)` before anything of realtime."""
import importlib.util, sys
def use(path):
    import realtime
    spec = importlib.util.spec_from_file_location("realtime._core", path)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    sys.modules["realtime._core"] = m; realtime._core = m
    return m
