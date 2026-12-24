"""Vision tower and planning head of LingBot-Navi as two fixed-size graphs.

The released code recomputes position tables from a grid argument and builds its attention mask in Python, both of
which stop a clean export. `FixedVision` and `FixedHead` hold the released weights and submodules, turn the tables
into constants for one image size and leave only tensor operations. They are also what `TorchBackend` runs.

    python -m realtime.vision.export_onnx --weights W --source LINGBOT_NAVI --out DIR [--fp16 | --int8] [--check]

Exported files contain model weights and must not be added to the repository.
"""
from __future__ import annotations

import argparse
import os
import sys
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F

from .lingbot_local import HORIZON, MAX_IMAGES, ROUTE_POINTS, VISION_WIDTH


def _rotate(x: torch.Tensor, cos: torch.Tensor, sin: torch.Tensor) -> torch.Tensor:
    a, b = x.chunk(2, -1)
    return x * cos + torch.cat((-b, a), -1) * sin


class FixedVision(nn.Module):
    """(patches, 1536) -> (patches / 4, 2560) for one image of a fixed size."""

    def __init__(self, tower: nn.Module, width: int, height: int, convolution: bool = False):
        """`convolution` keeps the released patch embedding, whose BF16 rounding differs in the last bit from the matrix product."""
        super().__init__()
        from transformers.vision_utils import get_vision_bilinear_indices_and_weights, get_vision_position_ids

        c = tower.config
        grid = torch.tensor([[1, height // c.patch_size, width // c.patch_size]])
        dtype = tower.patch_embed.proj.weight.dtype
        i, w = get_vision_bilinear_indices_and_weights(grid, num_grid_per_side=tower.num_grid_per_side, spatial_merge_size=c.spatial_merge_size)
        # The tables are rounded exactly like in the released loader, which casts the rotary frequencies with the model.
        position = (tower.pos_embed(i) * w[:, :, None]).sum(0).to(dtype)
        rotary = tower.rotary_pos_emb(get_vision_position_ids(grid, c.spatial_merge_size))
        emb = torch.cat((rotary, rotary), -1)
        self.register_buffer("position", position.clone())
        self.register_buffer("cos", emb.cos()[None].float())
        self.register_buffer("sin", emb.sin()[None].float())
        conv = tower.patch_embed.proj    # kernel equals stride: a plain matrix product on flattened patches
        self.embed = nn.Linear(conv.weight[0].numel(), conv.weight.shape[0], dtype=dtype)
        self.embed.weight.data, self.embed.bias.data = conv.weight.data.flatten(1), conv.bias.data
        self.released_embed = tower.patch_embed if convolution else None
        self.blocks, self.merger, self.heads = tower.blocks, tower.merger, c.num_heads

    def forward(self, pixel_values: torch.Tensor) -> torch.Tensor:
        x = (self.embed(pixel_values) if self.released_embed is None else self.released_embed(pixel_values)) + self.position
        n, d = x.shape
        for b in self.blocks:
            q, k, v = b.attn.qkv(b.norm1(x)).reshape(n, 3, self.heads, d // self.heads).permute(1, 2, 0, 3).unbind(0)
            q, k = _rotate(q.float(), self.cos, self.sin).to(v.dtype), _rotate(k.float(), self.cos, self.sin).to(v.dtype)
            a = F.scaled_dot_product_attention(q[None], k[None], v[None])[0]
            x = x + b.attn.proj(a.transpose(0, 1).reshape(n, d))
            x = x + b.mlp(b.norm2(x))
        m = self.merger
        return m.linear_fc2(m.act_fn(m.linear_fc1(m.norm(x).reshape(n // 4, 4 * d))))


class FixedHead(nn.Module):
    """route (B, 16, 3), visual tokens (B, N, 2560), metadata (B, N, 6), padding (B, N) -> waypoints, action logits, arrival logits."""

    def __init__(self, head: nn.Module):
        super().__init__()
        self.head = head
        width = head.config.hidden_dim
        from lingbot_navi.spatial_encoding import DEFAULT_SPATIAL_ROPE_SPEC

        with torch.no_grad():
            query = head.queries + head.slot_projection(head.query_slot_progress[:, None]) + head.modality[3] + head.mode_embedding.weight[0]
        self.register_buffer("query", query.detach().clone()[None])
        self.register_buffer("frequencies", DEFAULT_SPATIAL_ROPE_SPEC.inverse_frequencies("cpu")[:, None])
        self.register_buffer("order", torch.linspace(0.0, 1.0, ROUTE_POINTS)[None, :, None])
        self.heads, self.width = head.config.heads, width

    def forward(self, route, visual_tokens, visual_metadata, padding):
        h = self.head
        b = route.shape[0]
        phase = (route[..., None, :] * self.frequencies).flatten(-2)
        step = (route[:, 1:] - route[:, :-1]).square().sum(-1, keepdim=True).sqrt()
        arc = torch.cat((torch.zeros_like(step[:, :1]), step.cumsum(1)), 1)
        nav = h.route_encoder.projection(torch.cat((route, phase.sin(), phase.cos(), arc, self.order.expand(b, -1, -1)), -1)) + h.modality[0]
        images = h.visual_projection(visual_tokens) + h.visual_metadata(visual_metadata) + h.modality[1]
        x = torch.cat((images, nav, self.query.expand(b, -1, -1)), 1)
        n, q0 = x.shape[1], x.shape[1] - HORIZON
        # Conditions do not see the queries, nobody sees padding.
        hidden = torch.zeros(n, n, dtype=torch.bool, device=x.device)
        hidden[:q0, q0:] = True
        pad = torch.cat((padding, torch.zeros(b, n - padding.shape[1], dtype=torch.bool, device=x.device)), 1)
        x = x.masked_fill(pad[..., None], 0.0)
        mask = torch.zeros((), dtype=x.dtype, device=x.device).masked_fill(hidden[None, None] | pad[:, None, None, :], float("-inf"))
        for l in h.transformer.layers:
            q, k, v = F.linear(l.norm1(x), l.self_attn.in_proj_weight, l.self_attn.in_proj_bias).reshape(
                b, n, 3, self.heads, self.width // self.heads).permute(2, 0, 3, 1, 4).unbind(0)
            a = F.scaled_dot_product_attention(q, k, v, attn_mask=mask)
            x = x + l.self_attn.out_proj(a.transpose(1, 2).reshape(b, n, self.width))
            x = x + l.linear2(F.gelu(l.linear1(l.norm2(x))))
        f = h.transformer.norm(x)[:, q0:]
        return h.readout(f), h.action_readout(f), h.arrival_readout(f).squeeze(-1)


def load_official(weights: str, source: str):
    """Released loader with all its checks (weight, processor and configuration hashes)."""
    os.environ.setdefault("HF_HUB_OFFLINE", "1")
    if source not in sys.path:
        sys.path.insert(0, source)
    from lingbot_navi.local_planner.checkpoint import load_model

    w = Path(weights)
    return load_model(w / "local_planner/checkpoint.pt", w / "navigation_transformer", torch.device("cpu"))


def load_modules(weights: str, source: str, size: tuple[int, int] = (640, 480), precision: str = "bf16") -> tuple[FixedVision, FixedHead]:
    model, _, _, _ = load_official(weights, source)
    vision = FixedVision(model.vision, *size, convolution=precision == "bf16").eval().requires_grad_(False)
    head = FixedHead(model.head).eval().requires_grad_(False)
    if precision != "bf16":
        vision.float()
    if precision == "int8":
        vision = torch.ao.quantization.quantize_dynamic(vision, {nn.Linear}, torch.qint8)
    elif precision not in ("bf16", "fp32"):
        raise ValueError(f"unknown precision {precision!r}")
    return vision, head


def export(weights: str, source: str, out: Path, size: tuple[int, int], fp16: bool, images: int = MAX_IMAGES, opset: int = 17) -> dict[str, Path]:
    out.mkdir(parents=True, exist_ok=True)
    vision, head = load_modules(weights, source, size, "fp32")
    tokens = size[0] * size[1] // 1024
    dtype, tag = (torch.float16, "fp16") if fp16 else (torch.float32, "fp32")
    files = {"vision": out / f"vision_{size[0]}x{size[1]}_{tag}.onnx", "head": out / f"head_{images}x{tokens}_fp32.onnx"}
    if fp16:
        vision.half()
    common = dict(opset_version=opset, dynamo=False, do_constant_folding=True)
    with torch.inference_mode():
        torch.onnx.export(vision, (torch.zeros(tokens * 4, 1536, dtype=dtype),), str(files["vision"]), input_names=["pixel_values"],
                          output_names=["features"], **common)
        n = images * tokens
        route = torch.linspace(0, 1, ROUTE_POINTS)[None, :, None] * torch.tensor([[[4.0, 0.0, 0.0]]])
        torch.onnx.export(head, (route, torch.zeros(1, n, VISION_WIDTH), torch.zeros(1, n, 6), torch.zeros(1, n, dtype=torch.bool)),
                          str(files["head"]), input_names=["route", "visual_tokens", "visual_metadata", "padding"],
                          output_names=["waypoints", "action_logits", "arrival_logits"], **common)
    return files


def quantize(files: dict[str, Path]) -> dict[str, Path]:
    """Dynamic INT8 of the vision tower for CPUs (VNNI or AMX): weights per channel, activations at run time, no calibration."""
    from onnxruntime.quantization import QuantType, quantize_dynamic

    out = files["vision"].with_name(files["vision"].name.replace("_fp32", "_int8"))
    quantize_dynamic(str(files["vision"]), str(out), op_types_to_quantize=["MatMul", "Gemm"], per_channel=True, weight_type=QuantType.QInt8)
    return {**files, "vision": out}


def check(weights: str, source: str, files: dict[str, Path], size: tuple[int, int], threads: int = 2) -> dict:
    """Largest differences between the graphs in ONNX Runtime and the released precision in PyTorch, on synthetic input."""
    from .lingbot_local import OnnxBackend, TorchBackend, patches, token_metadata

    a = TorchBackend(weights, source, "bf16", threads, size)
    b = OnnxBackend(str(files["vision"]), str(files["head"]), threads)
    rng = np.random.default_rng(0)
    v, u = np.mgrid[0:size[1], 0:size[0]]
    fa, fb, meta = [], [], []
    for i in range(3):
        im = np.stack([127 + 90 * np.sin((u * (1 + i) + v) / 37), 127 + 90 * np.cos(v / 23 + i), (u + v + 40 * i) % 256], -1)
        x = patches(np.clip(im + rng.normal(0, 4, im.shape), 0, 255).astype(np.uint8))
        fa.append(a.encode(x))
        fb.append(b.encode(x))
        meta.append(token_metadata(size[1], size[0], -0.3 * (2 - i), [i < 2, i == 1, i == 2]))
    s = np.linspace(-0.5, 4, ROUTE_POINTS)
    route = np.column_stack([s, 0.05 * s ** 2, np.zeros(ROUTE_POINTS)]).astype(np.float32)
    xa, xb = a.head(route, fa, np.concatenate(meta)), b.head(route, fb, np.concatenate(meta))
    ref = np.concatenate([f.numpy() for f in fa])
    err = np.concatenate(fb).astype(np.float32) - ref
    d = np.linalg.norm(xa[0] - xb[0], axis=1)
    return {"feature_relative_rms": float(np.sqrt((err ** 2).mean() / (ref ** 2).mean())), "waypoint_max_m": float(d.max()),
            "waypoint_rms_m": float(np.sqrt((d ** 2).mean())), "same_actions": bool((xa[1].argmax(1) == xb[1].argmax(1)).all()),
            "arrival_logit_max": float(np.abs(xa[2] - xb[2]).max())}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--weights", required=True)
    ap.add_argument("--source", required=True, help="checkout of Robbyant/lingbot-navi")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--size", type=int, nargs=2, default=(640, 480), metavar=("WIDTH", "HEIGHT"))
    ap.add_argument("--fp16", action="store_true", help="vision tower in FP16; the head stays in FP32 as in the released TensorRT setup")
    ap.add_argument("--int8", action="store_true", help="additionally write a dynamically quantised vision tower")
    ap.add_argument("--opset", type=int, default=17, help="16 or lower writes layer norm and attention as basic operators for old TensorRT versions")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--threads", type=int, default=2)
    a = ap.parse_args()
    t = time.perf_counter()
    files = export(a.weights, a.source, a.out, tuple(a.size), a.fp16, opset=a.opset)
    if a.int8:
        files = quantize(files)
    for name, f in files.items():
        print(f"{name}: {f} {f.stat().st_size / 1e6:.1f} MB")
    print(f"exported in {time.perf_counter() - t:.1f} s")
    if a.check:
        print(check(a.weights, a.source, files, tuple(a.size), a.threads))


if __name__ == "__main__":
    main()
