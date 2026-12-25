import importlib, sys, traceback
sys.path.insert(0, "/home/user/G1")
for name in "realtime._core", "scipy", "mujoco", "websockets":
    sys.modules[name] = None
for name in "remote", "lingbot_local", "open_vocabulary":
    try: importlib.import_module("realtime.vision." + name); print(name, "ok")
    except Exception: traceback.print_exc()
