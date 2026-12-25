import sys, importlib.util, pathlib
s=importlib.util.spec_from_file_location("pl","/home/user/G1/fusion/prepare_local.py"); m=importlib.util.module_from_spec(s); s.loader.exec_module(m)
m.BASE="https://huggingface.co/robbyant/lingbot-navi/resolve/main"
print(m.prepare(None, pathlib.Path("/home/user/work/lingbot_local/weights_hf")))
