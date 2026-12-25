import json,pathlib
W=pathlib.Path("/home/user/work/lingbot_local")
N={"torch:bf16":"PyTorch BF16（官方精度）","torch:fp32":"PyTorch FP32","torch:int8":"PyTorch INT8 动态","onnx:fp32":"ONNX Runtime FP32","onnx:int8":"ONNX Runtime INT8 动态","openvino:bf16":"OpenVINO BF16","openvino:f32":"OpenVINO FP32"}
order=list(N); g=lambda d,ks: " / ".join(f"{d[k]:.0f}" for k in ks)
rd=lambda f:[json.loads(l) for l in open(W/f) if l.startswith("{")]
key=lambda r:(order.index(r["backend"]),r["threads"]); L=lambda r:f"{r['load_before_after'][0]}→{r['load_before_after'][1]}"
I=sorted(rd("latency_idle.jsonl"),key=key); O=rd("latency.jsonl")+rd("latency2.jsonl"); X=rd("latency3.jsonl")
O=sorted(O+[r for r in X if r["backend"]=="onnx:fp32"],key=key)
I+= [r for r in X if r["backend"]=="torch:int8"] ; I.sort(key=key)
rows="\n".join(f"| {N[r['backend']]} | {r['threads']} | {L(r)} | {g(r['vision_ms'],('p50','p95','p99','max'))} | {g(r['head_ms'],('p50','p95'))} | {g(r['total_ms'],('p50','p95','p99'))} | {r['vision_cpu_ms_per_thread']:.0f} / {r['head_cpu_ms_per_thread']:.0f} | {r['total_ms']['n']} |" for r in I)
loaded="\n".join(f"| {N[r['backend']]} | {r['threads']} | {L(r)} | {g(r['total_ms'],('p50','p95','p99'))} |" for r in O)
devs=[];seen=set()
for r in I:
    d=r.get("deviation"); k=(r["backend"],d and d["max_mm"])
    if not d or k in seen: continue
    seen.add(k); t=f"，{r['threads']} 线程" if r["backend"] in("torch:bf16",) else ""
    devs.append(f"| {N[r['backend']]}{t} | {d['max_mm']} / {d['p95_mm']} / {d['rms_mm']} | {d['first_action_equal']}/{d['steps']} | {d['all_actions_equal']*100:.0f}% | {d['arrival_max']} |")
s=(W/"parts/latency.md").read_text().replace("@@ROWS@@",rows).replace("@@DEVS@@","\n".join(devs)).replace("@@LOADED@@",loaded)
f=W/"parts/latcon.md"
if f.exists(): s=s.replace("@@LATCON@@",f.read_text().rstrip())
(W/"parts/out").mkdir(exist_ok=True); (W/"parts/out/latency.md").write_text(s); print(s)
