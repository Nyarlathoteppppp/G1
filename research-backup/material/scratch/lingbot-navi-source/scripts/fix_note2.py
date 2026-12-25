p = '/home/user/G1/docs/realtime/notes/lingbot-navi-source.md'
s = open(p, encoding='utf-8').read()
def rep(a, b):
    global s
    n = s.count(a); assert n == 1, (n, a[:60]); s = s.replace(a, b)
rep('所以把这些线性层**存成 BF16 与官方计算等价**（归一化层保持 FP32）。总量降到约 12.6 GB【推算】，仍偏紧。',
    '所以把这些线性层**存成 BF16 与官方计算完全等价**（归一化层保持 FP32；用官方类实测输出差为 0【实验】）。`Float32Module` 会拦截 `.to(bfloat16)`，要逐个改 `param.data`（`full_spatial.py:7-18`）。总量降到约 12.6 GB【推算】，仍偏紧。')
rep('5. `scripts/micro.py`、`scripts/cpu_bench.py`：CPU 算子与分段计时，**均在高负载下测得**，只用于数量级判断。',
    '5. `scripts/micro.py`、`scripts/cpu_bench.py`：CPU 算子与分段计时，**均在高负载下测得**，只用于数量级判断。安排了等待低负载后重测，但机器一直繁忙，没有得到空闲条件下的数字。\n6. `scripts/dtype_flow.py`：用官方 `FullSpatialModule` 与 transformers 5.9.0 的 `Qwen3_5RMSNorm` 验证空间块全程以 BF16 计算，FP32 存储与 BF16 存储输出逐元素相同（随机小矩阵）。')
open(p, 'w', encoding='utf-8').write(s)
