import sys, time, numpy as np, onnxruntime as ort
p = sys.argv[1]
so = ort.SessionOptions(); so.intra_op_num_threads = 4
s = ort.InferenceSession(p, so, providers=['CPUExecutionProvider'])
print('ort', ort.__version__)
for i in s.get_inputs(): print('IN ', i.name, i.shape, i.type)
for o in s.get_outputs(): print('OUT', o.name, o.shape, o.type)
i = s.get_inputs()[0]
shape = [d if isinstance(d, int) else 1 for d in i.shape]
x = np.random.rand(*shape).astype(np.float32)
s.run(None, {i.name: x})
t = []
for _ in range(10):
    a = time.perf_counter(); out = s.run(None, {i.name: x}); t.append((time.perf_counter() - a) * 1e3)
print('input used', x.shape, 'out', [o.shape for o in out][:3], 'median ms %.1f  max %.1f' % (np.median(t), max(t)))
