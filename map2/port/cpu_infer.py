# /// script
# requires-python = ">=3.12"
# dependencies = ["torch>=2.8","numpy","opencv-python-headless","pillow"]
# ///
"""CPU FP32 adaptation of the Robbyant streaming base. No model or data retrieval."""

import torch
from lingbot_map2.aggregator import stream
from lingbot_map2.models.gcr_stream import GCRStream
from lingbot_map2.utils import cli
from torch.nn import functional as F


class CpuKV:
    """Preserve the scale prefix, trailing patch window and full special history."""

    dtype = torch.float32

    def __init__(self, *, layers, scale, window, **kwargs):
        self.scale, self.window = scale, window
        self.patches = [[] for _ in range(layers)]
        self.specials = [[] for _ in range(layers)]
        self.pending = {}

    def begin(self):
        self.pending = {}

    def write(self, layer, k, v):
        self.pending[layer] = (torch.stack([k[5:], v[5:]]), torch.stack([k[:5], v[:5]]))

    def _pages(self, layer):
        patches = self.patches[layer] + [self.pending[layer][0]]
        if len(patches) > self.scale + self.window:
            del patches[self.scale]
        return patches

    def run(self, layer, q):
        chunks = self._pages(layer) + self.specials[layer] + [self.pending[layer][1]]
        k, v = torch.cat(chunks, dim=1).transpose(1, 2)
        out = F.scaled_dot_product_attention(
            q.transpose(0, 1).unsqueeze(0), k.unsqueeze(0), v.unsqueeze(0)
        )
        return out[0].transpose(0, 1)

    def commit(self):
        for layer, (_, special) in self.pending.items():
            self.patches[layer] = self._pages(layer)
            self.specials[layer].append(special)
        self.rollback()

    def rollback(self):
        self.pending = {}


def cpu_stream(self, *, output_device="cpu", **kwargs):
    if self._stream is not None:
        raise RuntimeError("stream already open")
    self._stream = stream.Stream(self, output_device=output_device, depth_chunk_size=1)
    return self._stream


def cpu_load(*args, **kwargs):
    from lingbot_map2.models.gcr_stream import load_model

    model = load_model(*args, **kwargs)
    model.metadata.update(
        precision="CPU FP32",
        attention="PyTorch SDPA in prefix and online (local adaptation)",
    )
    return model


stream.PagedKVCache = CpuKV
GCRStream.create_stream = cpu_stream
cli.load_model = cpu_load

if __name__ == "__main__":
    import sys

    torch.set_num_threads(6)
    sys.argv.extend(["--device", "cpu", "--no-compile"])
    cli.main()
