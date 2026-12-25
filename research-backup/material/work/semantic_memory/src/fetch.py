"""Range-download the LingBot-Navi checkpoint, storing the spatial-block linear weights as BF16. Resumable per tensor."""
import json, re, struct, sys, time, threading, queue
from pathlib import Path
import urllib.request, urllib.error
import torch

URL = "https://huggingface.co/robbyant/lingbot-navi/resolve/main/navigation_transformer/model.safetensors"
OUT = Path("/home/user/work/semantic_memory/ckpt")
UA = {"User-Agent": "python-urllib"}
CH = 96 << 20
SZ = {"F32": 4, "BF16": 2}

def ranged(a, b):  # [a, b)
    wait = 5
    for _ in range(12):
        try:
            req = urllib.request.Request(URL, headers={**UA, "Range": f"bytes={a}-{b-1}"})
            with urllib.request.urlopen(req, timeout=120) as r:
                assert r.status == 206, r.status
                d = r.read()
            assert len(d) == b - a, (len(d), b - a)
            return bytearray(d)
        except urllib.error.HTTPError as e:
            w = float(e.headers.get("Retry-After") or wait)
            print("http", e.code, "wait", w, flush=True)
        except Exception as e:
            w = wait
            print("err", type(e).__name__, str(e)[:80], flush=True)
        time.sleep(w); wait = min(120, wait * 2)
    raise SystemExit("giving up")

n = struct.unpack("<Q", bytes(ranged(0, 8)))[0]
head = json.loads(bytes(ranged(8, 8 + n)))
meta = head.pop("__metadata__")
base = 8 + n
items = sorted(((k, v["dtype"], v["shape"], *v["data_offsets"]) for k, v in head.items()), key=lambda x: x[3])

def group(k): return "spatial" if ".ego.backbone." in k else "rest"
def odtype(k, d, s): return "BF16" if group(k) == "spatial" and len(s) == 2 else d

files, loc = {}, {}
for g in ("spatial", "rest"):
    h, off = {"__metadata__": meta}, 0
    for k, d, s, a, b in items:
        if group(k) == g:
            od = odtype(k, d, s); sz = (b - a) * SZ[od] // SZ[d]
            h[k] = {"dtype": od, "shape": s, "data_offsets": [off, off + sz]}
            loc[k] = (g, off); off += sz
    # 64-byte aligned payload keeps mmapped tensors usable by oneDNN without copies.
    raw = json.dumps(h, separators=(",", ":")).encode(); raw += b" " * (-(len(raw) + 8) % 64)
    p = OUT / f"{g}.safetensors"
    if not p.exists():
        with open(p, "wb") as f:
            f.write(struct.pack("<Q", len(raw)) + raw); f.truncate(8 + len(raw) + off)
    files[g] = (open(p, "r+b"), 8 + len(raw))
donefile = OUT / "done.txt"
done = set(donefile.read_text().split()) if donefile.exists() else set()
todo = [i for i in items if i[0] not in done]
batches, cur = [], []
for it in todo:
    if cur and (it[4] - cur[0][3] > CH or it[3] != cur[-1][4]):
        batches.append(cur); cur = []
    cur.append(it)
if cur: batches.append(cur)
print("tensors", len(items), "todo", len(todo), "batches", len(batches), flush=True)
lock, q, t0, got = threading.Lock(), queue.Queue(), time.time(), [0]
for b in batches: q.put(b)
def work():
    while True:
        try: b = q.get_nowait()
        except queue.Empty: return
        a0 = b[0][3]; data = ranged(base + a0, base + b[-1][4])
        for k, d, s, a, e in b:
            buf = memoryview(data)[a - a0:e - a0]
            if odtype(k, d, s) != d:
                buf = torch.frombuffer(buf, dtype=torch.float32).to(torch.bfloat16).view(torch.uint8).numpy().tobytes()
            with lock:
                f, o = files[loc[k][0]]
                f.seek(o + loc[k][1]); f.write(buf); f.flush()
                with open(donefile, "a") as df: df.write(k + "\n")
        got[0] += len(data)
        print(f"{got[0]/1e9:.2f} GB {got[0]/1e6/(time.time()-t0):.0f} MB/s left {q.qsize()}", flush=True)
ts = [threading.Thread(target=work) for _ in range(3)]
[t.start() for t in ts]; [t.join() for t in ts]
print("DONE", len(set(donefile.read_text().split())), flush=True)
