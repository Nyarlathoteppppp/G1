"""Optional, per-session reuse of frozen vision features for repeated images.
The upstream visual encoder runs once per observation batch, including old views.
Leave its processor, role/time embeddings and local head unchanged.
"""

from types import SimpleNamespace

import torch


class LastViews:
    def __init__(self, forward):
        self.forward = forward
        self.reset()

    def reset(self):
        self.previous = []
        self.stats = dict(total_images=0, encoded_images=0, reused_images=0)

    def __call__(self, pixels, *, grid_thw):
        # Images are independently encoded by the released visual transformer.
        # Compare actual resized patches as well as dimensions. Frame numbers
        # alone could mix clips or differently processed pictures.
        dims = grid_thw.detach().cpu().tolist()
        parts = pixels.split([t * h * w for t, h, w in dims])
        active = []
        self.stats["total_images"] += len(dims)
        for i, (size, part) in enumerate(zip(dims, parts)):
            old = next((v for v in self.previous if v[0] == size and torch.equal(v[1], part)), None)
            if old is not None:
                active.append(old)
                self.stats["reused_images"] += 1
                continue
            result = self.forward(part, grid_thw=grid_thw[i : i + 1])
            # Clone the selected image to avoid keeping its entire old batch alive.
            active.append((size, part.detach().clone(), result.pooler_output.detach()))
            self.stats["encoded_images"] += 1
        self.previous = active
        return SimpleNamespace(pooler_output=torch.cat([v[2] for v in active]))


def install(model):
    if model.training or model.vision.training:
        raise ValueError("仅供冻结视觉编码器的离线推理")
    cache = LastViews(model.vision.forward)
    model.vision.forward = cache
    return cache
