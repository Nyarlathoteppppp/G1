"""NumPy inference of the public G1 walking policy (unitree_rl_gym `deploy/pre_train/g1/motion.pt`, BSD-3).

The checkpoint is a TorchScript archive with an LSTM (47 -> 64) and an MLP (64 -> 32 -> 12, ELU). It is
read with a restricted unpickler, so neither torch nor any code inside the file is needed. The weights
are not part of this repository.
"""
from __future__ import annotations

import io
import pickle
import zipfile

import numpy as np


class _Inert:
    def __init__(self, *_):
        self.state = {}

    def __setstate__(self, s):
        self.state = s


class _Unpickler(pickle.Unpickler):
    def __init__(self, data: bytes, blobs: dict):
        super().__init__(io.BytesIO(data))
        self._blobs = blobs

    def persistent_load(self, pid):
        return self._blobs[pid[2]]

    def find_class(self, module, name):
        if (module, name) == ("torch._utils", "_rebuild_tensor_v2"):
            return lambda storage, offset, size, stride, *_: storage[offset: offset + int(np.prod(size))].reshape(size)
        if (module, name) == ("torch._utils", "_rebuild_parameter"):
            return lambda data, *_: data
        if module == "torch" and name.endswith("Storage"):
            return name
        if (module, name) == ("collections", "OrderedDict"):
            return dict
        return _Inert  # every other class becomes an empty container, nothing is imported


def load_weights(path) -> dict[str, np.ndarray]:
    with zipfile.ZipFile(path) as z:
        root = z.namelist()[0].split("/")[0]
        blobs = {n.rsplit("/", 1)[1]: np.frombuffer(z.read(n), "<f4") for n in z.namelist() if n.startswith(root + "/data/")}
        top = _Unpickler(z.read(root + "/data.pkl"), blobs).load()
    out: dict[str, np.ndarray] = {}

    def walk(o, prefix):
        for k, v in (o.state.items() if isinstance(o, _Inert) and isinstance(o.state, dict) else ()):
            if isinstance(v, np.ndarray):
                out[prefix + k] = np.array(v, np.float32)
            elif isinstance(v, _Inert):
                walk(v, prefix + k + ".")

    walk(top, "")
    return out


class WalkingPolicy:
    def __init__(self, path):
        w = load_weights(path)
        self._wi, self._wh = w["memory.weight_ih_l0"], w["memory.weight_hh_l0"]
        self._b = w["memory.bias_ih_l0"] + w["memory.bias_hh_l0"]
        self._mlp = (w["actor.0.weight"], w["actor.0.bias"], w["actor.2.weight"], w["actor.2.bias"])
        self.reset()

    def reset(self) -> None:
        self._h, self._c = np.zeros(64, np.float32), np.zeros(64, np.float32)

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        g = self._wi @ obs + self._wh @ self._h + self._b
        i, f, o = (1.0 / (1.0 + np.exp(-g[s:s + 64])) for s in (0, 64, 192))
        self._c = f * self._c + i * np.tanh(g[128:192])
        self._h = o * np.tanh(self._c)
        a, b, c, d = self._mlp
        y = a @ self._h + b
        y = np.where(y > 0, y, np.expm1(np.minimum(y, 0)))
        return c @ y + d
