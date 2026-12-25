"""Torch-free loader + inference for unitree_rl_gym motion.pt (LSTM 47->64, ELU MLP 64->32->12).

A TorchScript file is a zip; tensors are raw little-endian float32 blobs data/<k>. The mapping
name -> blob is read from data.pkl with a restricted unpickler (nothing is executed or imported).
"""
import io, pickle, zipfile
import numpy as np


class _Obj:
    def __init__(self, *a): self.state = {}
    def __setstate__(self, s): self.state = s


class _Unpickler(pickle.Unpickler):
    def __init__(self, f, blobs):
        super().__init__(f); self.blobs = blobs
    def persistent_load(self, pid):                 # ('storage', type, key, device, numel)
        return self.blobs[pid[2]]
    def find_class(self, module, name):
        if (module, name) == ("torch._utils", "_rebuild_tensor_v2"):
            def rebuild(st, off, size, stride, *_):
                n = int(np.prod(size)) if size else 1
                a = st[off:off + n].reshape(size)
                expect = [int(np.prod(size[i + 1:])) for i in range(len(size))]
                assert list(stride) == expect or 1 in size, "non-contiguous tensor"
                return a
            return rebuild
        if (module, name) == ("torch._utils", "_rebuild_parameter"):
            return lambda d, *_: d
        if module == "torch" and name.endswith("Storage"):
            return name
        if (module, name) == ("collections", "OrderedDict"):
            return dict
        return _Obj                                    # every other class becomes an inert container


def load_weights(path):
    z = zipfile.ZipFile(path)
    root = z.namelist()[0].split("/")[0]
    blobs = {n.rsplit("/", 1)[1]: np.frombuffer(z.read(n), "<f4") for n in z.namelist() if n.startswith(root + "/data/")}
    top = _Unpickler(io.BytesIO(z.read(root + "/data.pkl")), blobs).load()
    out = {}
    def walk(o, prefix):
        for k, v in (o.state.items() if isinstance(o, _Obj) else ()):
            if isinstance(v, np.ndarray): out[prefix + k] = v
            elif isinstance(v, _Obj): walk(v, prefix + k + ".")
    walk(top, "")
    return out


class G1Policy:
    def __init__(self, path):
        w = {k: np.array(v, np.float32) for k, v in load_weights(path).items()}
        self.w = w
        self.Wi, self.Wh = w["memory.weight_ih_l0"], w["memory.weight_hh_l0"]
        self.b = w["memory.bias_ih_l0"] + w["memory.bias_hh_l0"]
        self.A0, self.a0, self.A1, self.a1 = w["actor.0.weight"], w["actor.0.bias"], w["actor.2.weight"], w["actor.2.bias"]
        self.reset()
    def reset(self):
        self.h = np.zeros(64, np.float32); self.c = np.zeros(64, np.float32)
    def __call__(self, x):
        g = self.Wi @ x + self.Wh @ self.h + self.b
        i, f, o = (1.0 / (1.0 + np.exp(-g[s:s + 64])) for s in (0, 64, 192))
        self.c = f * self.c + i * np.tanh(g[128:192])
        self.h = o * np.tanh(self.c)
        y = self.A0 @ self.h + self.a0
        y = np.where(y > 0, y, np.expm1(np.minimum(y, 0)))
        return self.A1 @ y + self.a1
