# /// script
# requires-python = ">=3.12"
# dependencies = ["torch>=2.8","numpy","opencv-python-headless","pillow"]
# ///
"""Compare our CPU cache with explicit visibility over packed all-time tensors."""

import torch
from cpu_infer import CpuKV
from torch.nn.functional import scaled_dot_product_attention


def run():
    torch.manual_seed(42)
    cache = CpuKV(layers=2, scale=8, window=3)
    committed = [[], []]
    for i in range(18):
        cache.begin()
        for layer in range(2):
            q, k, v = torch.randn(3, 12, 4, 8)
            cache.write(layer, k, v)
            pred = cache.run(layer, q)
            allkv = torch.stack(committed[layer] + [torch.stack((k, v))], dim=1)
            mask = torch.ones(len(committed[layer]) + 1, 12, dtype=torch.bool)
            if len(mask) > 11:
                mask[8:-3, 5:] = False
            K, V = allkv[:, mask].transpose(1, 2)
            base = scaled_dot_product_attention(q.transpose(0, 1), K, V)
            torch.testing.assert_close(pred, base.transpose(0, 1), rtol=1e-5, atol=1e-6)
            if i not in (9, 13):
                committed[layer].append(torch.stack((k, v)))
        if i not in (9, 13):
            cache.commit()
        else:
            cache.rollback()
    print("Passed 36 SDPA comparisons across prefix, eviction and rollback.")


if __name__ == "__main__":
    run()
