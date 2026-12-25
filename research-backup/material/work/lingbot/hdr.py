import struct,json,urllib.request
u="https://huggingface.co/robbyant/lingbot-navi/resolve/main/navigation_transformer/model.safetensors"
def rng(a,b):
    r=urllib.request.Request(u,headers={"Range":f"bytes={a}-{b}"}); return urllib.request.urlopen(r,timeout=60).read()
n=struct.unpack("<Q",rng(0,7))[0]; h=json.loads(rng(8,8+n-1)); m=h["__metadata__"]
k="lingbotnavi" if "lingbotnavi" in m else "ling_nav"
j=json.loads(m[k]); print(json.dumps({a:b for a,b in j.items() if a!="base_config"},ensure_ascii=False)[:4000])
