"""LingBot-Navi global model driven by a live LiDAR memory.

The published classes and decoding rules are used unchanged. Three things around them are different,
because the published entry point needs 16 GB of weights in memory, a file on disk per question and one
full prompt evaluation per generated token:

* weights are memory-mapped and the spatial blocks can be dropped once the memory is encoded;
* the prompt is evaluated once and every later token reuses the attention keys and recurrent states;
* memory comes from SpatialMemory, and all positions go in and out in the map frame.

An answer describes the world at `t_obs` for memory `version`. It takes seconds, so it belongs in a worker
and never in the control path. Needs torch, transformers 5.9 and a clone of Robbyant/lingbot-navi (Apache-2.0, except the
pose heads, which are adapted from Pi3 and carry their own license text).
"""
from __future__ import annotations

import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import torch

from realtime.geometry import matrix_to_quat, quat_to_matrix, transform
from realtime.semantic_memory.memory import ModelInput

PATCH = 32


def yield_memory(required_gb: float) -> None:
    """Refuses to start when memory is short and makes this process the first one the kernel stops, not the odometry."""
    info = dict(line.split(":") for line in Path("/proc/meminfo").read_text().splitlines())
    free = float(info["MemAvailable"].split()[0]) / 1e6
    if free < required_gb:
        raise MemoryError(f"{free:.1f} GB available, {required_gb:.1f} GB required")
    Path("/proc/self/oom_score_adj").write_text("1000")


def _published(repo: str | Path):
    if str(repo) not in sys.path:
        sys.path.insert(0, str(repo))
    import lingbot_navi.navigation_transformer.api as api

    return api


@dataclass
class Answer:
    task: str
    question: str
    t_obs: float                         # newest observation in the memory, or exposure time of the query image
    memory_version: int
    text: str
    finish_reason: str
    centers: np.ndarray                  # (K, 3) map frame
    viewpoints: np.ndarray               # (K, 4) x y z yaw, map frame
    pose: np.ndarray | None = None       # T_map_camera (forward-left-up axes)
    path: np.ndarray | None = None       # (80, 3) map frame
    timing: dict = field(default_factory=dict)
    raw: object = field(default=None, repr=False)

    @property
    def found(self) -> bool:
        return self.finish_reason in ("eos", "trajectory_complete") and (len(self.centers) > 0 or self.pose is not None or self.path is not None)


def crop_to_published_format(bgr: np.ndarray) -> np.ndarray:
    """Cuts top and bottom to 640:352, the format of the published query images. Wider images are returned unchanged."""
    h, w = bgr.shape[:2]
    keep = round(w * 352 / 640 / 32) * 32
    top = (h - keep) // 2
    return bgr if keep >= h else bgr[top:top + keep]


class _GatedDeltaState:
    """The part of the transformers cache interface that the recurrent layers use."""

    class _Layer:
        conv_states = recurrent_states = None

    def __init__(self, layers: int):
        self.layers = [self._Layer() for _ in range(layers)]

    def has_previous_state(self, i: int) -> bool:
        return self.layers[i].recurrent_states is not None

    def update_conv_state(self, value, i: int) -> None:
        self.layers[i].conv_states = value.clone()

    def update_recurrent_state(self, value, i: int) -> None:
        self.layers[i].recurrent_states = value


class IncrementalPrompt:
    """Evaluates appended prompt tokens only. Same arithmetic as EgoBlockQwen35.forward_prompt: text is causal,
    image tokens see the memory and each other, trajectory queries see everything before them and each other."""

    def __init__(self, backbone, prefixes):
        self.backbone, self.prefixes = backbone, prefixes
        self.n = 0
        self.last: torch.Tensor | None = None       # hidden states of the newest append
        self.keys = [None] * len(prefixes)
        self.values = [None] * len(prefixes)
        self.recurrent = _GatedDeltaState(len(backbone.text_model.layers))

    def append(self, x: torch.Tensor, position_ids: torch.Tensor, kind: str) -> torch.Tensor:
        """x (1, S, D), position_ids (3, S); kind is text, image or trajectory. Returns final hidden states."""
        from lingbot_navi.navigation_transformer.model.attention import dense_attention
        from lingbot_navi.navigation_transformer.model.ego_blocks.backbone import _apply_rotary

        text = self.backbone.text_model
        rope = text.rotary_emb(x, position_ids[:, None])
        route = "trajectory" if kind == "trajectory" else "prompt"
        a = 0
        for i, layer in enumerate(text.layers):
            h = layer.input_layernorm(x)
            if hasattr(layer, "linear_attn"):
                x = x + layer.linear_attn(hidden_states=h, cache_params=self.recurrent, attention_mask=None)
            else:
                at = layer.self_attn
                q, k, v, gate = self.backbone._project_attention(at, h, route=route)
                q, k = _apply_rotary(q, k, tuple(t.to(q) for t in rope))
                mk, mv = self.prefixes[a]
                own_k = k if self.keys[a] is None else torch.cat((self.keys[a], k), 2)
                own_v = v if self.values[a] is None else torch.cat((self.values[a], v), 2)
                see_k, see_v = (k, v) if kind == "image" else (own_k, own_v)
                out = dense_attention(at, q, torch.cat((mk, see_k), 2), torch.cat((mv, see_v), 2), causal=kind == "text")
                self.keys[a], self.values[a] = own_k, own_v
                x = x + self.backbone._project_linear(at.o_proj, out.flatten(2) * gate.sigmoid(), route=route)
                a += 1
            x = x + layer.mlp(layer.post_attention_layernorm(x))
        self.n += x.shape[1]
        return text.norm(x)


def _incremental_run_branches(adapter, passes: list):
    """Drop-in for LingBotNaviJointAdapter._run_branches. The published decoder only appends to a branch and reads
    the newest hidden states, so returning those is enough."""
    tok = adapter.tokenizer.convert_tokens_to_ids
    marks = dict(vision_start=tok("<|vision_start|>"), vision_end=tok("<|vision_end|>"), image_token=tok("<|image_pad|>"))
    from lingbot_navi.navigation_transformer.model.prompt_metadata import image_bounds

    def run(branches, spatial, scene_cache=None):
        t0 = time.perf_counter()
        branch, = branches
        encoded, blocks, _ = spatial["_scene_cache"][0]
        if scene_cache is not None:
            scene_cache["scenes"] = spatial["_scene_cache"]
        s = branch.cache.get("incremental")
        if s is None:
            s = branch.cache["incremental"] = IncrementalPrompt(adapter.ego.backbone, encoded[1])
            branch.cache["span"] = image_bounds(tuple(branch.ids.tolist()), **marks)
            branch.cache["image_end"] = branch.cache["span"][1]
        a, b = branch.cache["span"]
        ids = branch.ids[s.n:]
        if not len(ids):        # nothing is fed back after a viewpoint, so its hidden state is asked for twice
            return {0: s.last}, {0: encoded[0][0]}
        x = adapter._overlay_embeddings(ids, branch.embeds[s.n:])
        index = torch.arange(s.n, s.n + len(ids))
        kind = torch.where((index >= a) & (index < b), 1, torch.where(ids == -1, 2, 0)).tolist()
        cuts = [0] + [i for i in range(1, len(kind)) if kind[i] != kind[i - 1]] + [len(kind)]
        out, start = [], s.n
        for i, j in zip(cuts[:-1], cuts[1:]):
            out.append(s.append(x[None, i:j], branch.positions[:, start + i:start + j], ("text", "image", "trajectory")[kind[i]])[0])
        adapter._block_outputs[id(branch)] = blocks
        passes.append((len(ids), time.perf_counter() - t0))
        s.last = torch.cat(out)
        return {0: s.last}, {0: encoded[0][0]}

    return run


class Int8Linear(torch.nn.Module):
    """Weight-only INT8, one scale per output. Keeps 1 byte per weight in private memory, which matters when the page cache
    cannot hold the BF16 file. Single tokens use the INT8 kernel; longer inputs are faster after expansion to BF16."""

    def __init__(self, weight: torch.Tensor):
        super().__init__()
        self.in_features, self.out_features = weight.shape[1], weight.shape[0]
        q, scale = torch.empty(weight.shape, dtype=torch.int8), torch.empty(len(weight), dtype=torch.bfloat16)
        for a in range(0, len(weight), 1024):           # the output matrix alone would need 5 GB of FP32 temporaries
            w = weight[a:a + 1024].float()
            scale[a:a + 1024] = w.abs().amax(1).clamp_min(1e-12) / 127
            q[a:a + 1024] = torch.round(w / scale[a:a + 1024].float()[:, None]).clamp_(-127, 127)
        self.register_buffer("weight", q)
        self.register_buffer("scale", scale)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        flat = x.reshape(-1, self.in_features)
        if len(flat) <= 2 and x.dtype == torch.bfloat16:
            return torch._weight_int8pack_mm(flat, self.weight, self.scale).view(*x.shape[:-1], self.out_features)
        return torch.nn.functional.linear(x, (self.weight.to(torch.bfloat16) * self.scale[:, None]).to(x.dtype))


def quantize_language_model(model) -> int:
    """Replaces the frozen matrices of the 32 language layers and the output layer. LoRA, norms, spatial blocks, vision and
    regression heads keep their precision. Returns the number of replaced layers."""
    n = 0
    for m in model.model.language_model.layers.modules():
        for name, child in list(m.named_children()):
            if type(child) is torch.nn.Linear and child.weight.dtype == torch.bfloat16 and child.bias is None:
                setattr(m, name, Int8Linear(child.weight))
                n += 1
    model.lm_head = Int8Linear(model.lm_head.weight)
    return n + 1


def _restore_buffers(model) -> None:
    """Non-persistent buffers are not in the checkpoint and have to be computed after building on the meta device."""
    from lingbot_navi.navigation_transformer.model.coordinate_encoding import ordered_query_progress_encoding
    from transformers.models.qwen3_5.modeling_qwen3_5 import Qwen3_5TextRotaryEmbedding, Qwen3_5VisionRotaryEmbedding

    ego = model.lingbotnavi_trajectory_adapter.ego
    text = model.model.language_model
    text.rotary_emb = Qwen3_5TextRotaryEmbedding(text.config)
    v = model.model.visual.config
    model.model.visual.rotary_pos_emb = Qwen3_5VisionRotaryEmbedding(v.hidden_size // v.num_heads // 2)
    queries, width = ego.prompt_embedding.trajectory_queries.shape
    ego.prompt_embedding.progress = ordered_query_progress_encoding(queries, width)
    line = torch.linspace(0.0, 1.0, 80)[1:-1, None]
    ego.trajectory_progress = line.clone()
    if hasattr(ego.trajectory_head, "progress"):
        ego.trajectory_head.progress = line.clone()
    left = [n for n, b in model.named_buffers() if b.is_meta] + [n for n, p in model.named_parameters() if p.is_meta and ".ego.backbone." not in n]
    if left:
        raise RuntimeError(f"uninitialised tensors: {left[:5]}")


class LingBotGlobal:
    """`weights` holds processor files plus rest.safetensors and spatial.safetensors, the published checkpoint split by
    module with the spatial-block matrices stored as BF16 (the published layers cast them to BF16 on every call).
    `int8` quantises the language matrices while loading: about 4.3 GB of private memory instead of 8.4 GB of mapped file."""

    def __init__(self, weights: str | Path, repo: str | Path, keep_spatial: bool = False, int8: bool = False):
        from safetensors import safe_open
        from transformers import AutoProcessor, Qwen3_5Config, Qwen3_5ForConditionalGeneration
        from transformers.initialization import no_init_weights

        yield_memory(6.5 if int8 else 3.0)
        api = _published(repo)
        self._safe_open = safe_open
        self.dir = Path(weights)
        self.keep_spatial = keep_spatial
        self.meta = api.read_metadata(self.dir / "rest.safetensors")
        self.processor = AutoProcessor.from_pretrained(self.dir / "proc", local_files_only=True)
        config = Qwen3_5Config.from_dict(self.meta["base_config"])
        with torch.device("meta"), no_init_weights():
            model = Qwen3_5ForConditionalGeneration._from_config(config, dtype=getattr(torch, self.meta["base_dtype"]), attn_implementation="sdpa")
        api.attach_adapter(model, self.processor, self.meta)
        state = self._read("rest.safetensors")
        state.update({k: state[v] for k, v in self.meta["shared_tensors"].items()})
        r = model.load_state_dict(state, strict=False, assign=True)
        if r.unexpected_keys or any(".ego.backbone." not in k for k in r.missing_keys):
            raise ValueError(f"checkpoint does not fit: {r.unexpected_keys[:3]} {r.missing_keys[:3]}")
        api.configure_runtime(model)
        _restore_buffers(model)
        if int8:
            quantize_language_model(model)
        self.model = model.eval().requires_grad_(False)
        self.adapter = model.lingbotnavi_trajectory_adapter
        self.passes: list[tuple[int, float]] = []       # (tokens, seconds) of every forward pass of the last question
        self.published_run_branches = self.adapter._run_branches
        self.adapter._run_branches = _incremental_run_branches(self.adapter, self.passes)
        self._backbone_names = r.missing_keys
        self._encoded: tuple[ModelInput, dict] | None = None

    def _read(self, name: str) -> dict:
        with self._safe_open(str(self.dir / name), framework="pt", device="cpu") as f:
            return {k: f.get_tensor(k) for k in f.keys()}   # slices of one memory map, no copy

    # ---- memory -------------------------------------------------------------------------------
    @torch.inference_mode()
    def encode(self, m: ModelInput) -> float:
        """Runs the 16 spatial blocks over the whole memory. Must be repeated whenever the memory changes. Returns seconds."""
        t0 = time.perf_counter()
        if self.model.lingbotnavi_trajectory_adapter.ego.backbone.local_blocks["3"].mlp.up_proj.weight.is_meta:
            r = self.model.load_state_dict(self._read("spatial.safetensors"), strict=False, assign=True)
            if r.unexpected_keys:
                raise ValueError(f"unexpected spatial weights {r.unexpected_keys[:3]}")
        n = len(m.memory_xyz)
        spatial = dict(memory_xyz=torch.from_numpy(m.memory_xyz), memory_features=torch.from_numpy(m.memory_features),
                       block_cu_seqlens=torch.from_numpy(m.block_cu_seqlens), scene_block_cu_seqlens=torch.tensor([0, len(m.block_cu_seqlens) - 1], dtype=torch.int32))
        scenes = self.adapter._encode_scene_memories(spatial, torch.zeros(1, dtype=self.model.get_input_embeddings().weight.dtype))
        if not self.keep_spatial:
            blank = {k: torch.empty_like(v, device="meta") for k, v in self.model.state_dict().items() if k in set(self._backbone_names)}
            self.model.load_state_dict(blank, strict=False, assign=True)
        self._encoded = (m, scenes)
        assert scenes[0][2] == n
        return time.perf_counter() - t0

    def save_encoded(self, path: str | Path) -> None:
        """Keeps the encoded memory (attention keys and values of the 8 full-attention layers), so that questions about the
        same memory version need neither the spatial blocks nor another encoding."""
        m, scenes = self._encoded
        (_, prefixes), blocks, _ = scenes[0]
        torch.save(dict(prefixes=prefixes, blocks=blocks, memory_xyz=torch.from_numpy(m.memory_xyz), T_map_memory=torch.from_numpy(m.T_map_memory),
                        version=m.version, t=m.t, offsets=torch.from_numpy(m.block_cu_seqlens)), path)

    def load_encoded(self, path: str | Path) -> None:
        d = torch.load(path, weights_only=True, mmap=True)
        n = len(d["memory_xyz"])
        m = ModelInput(d["memory_xyz"].numpy(), np.zeros((n, 0), np.float32), d["offsets"].numpy(), d["T_map_memory"].numpy(), np.arange(n), d["version"], d["t"])
        self._encoded = (m, {0: ((torch.zeros(1, 1, 1), tuple(d["prefixes"])), d["blocks"], n)})

    @torch.inference_mode()
    def patch_features(self, bgr: np.ndarray) -> np.ndarray:
        """(rows, cols, 2560) features of an image whose sides are multiples of 32, as in the published extractor."""
        from PIL import Image

        h, w = bgr.shape[:2]
        if h % PATCH or w % PATCH:
            raise ValueError("image sides must be multiples of 32")
        x = self.processor.image_processor(images=Image.fromarray(np.ascontiguousarray(bgr[..., ::-1])), do_resize=False, return_tensors="pt")
        out = self.model.model.visual(x["pixel_values"], grid_thw=x["image_grid_thw"], return_dict=True)
        return out.pooler_output.reshape(h // PATCH, w // PATCH, -1).float().numpy()

    # ---- questions ----------------------------------------------------------------------------
    def ground(self, description: str, max_tokens: int = 160, max_objects: int = 10) -> Answer:
        """Finds all objects that match the description in the encoded memory."""
        return self._ask("grounding", description, max_tokens=max_tokens, max_centers=max_objects)

    def localize(self, bgr: np.ndarray, t_obs: float, max_tokens: int = 80) -> Answer:
        """Camera pose from one image. The model gets no intrinsics, so the picture format matters: 4:3 images at 90 deg were
        placed about 0.8 m too far back, the published 640x352 format was not (two views, see lingbot-global-bridge.md)."""
        return self._ask("localization", "Localize", image=crop_to_published_format(bgr), t_obs=t_obs, max_tokens=max_tokens)

    def route(self, bgr: np.ndarray, t_obs: float, T_map_cam_flu: np.ndarray, goal_map: np.ndarray, max_tokens: int = 40) -> Answer:
        """80-point route from the camera pose of the odometry, which replaces the image localisation of the model."""
        T = self._memory.T_memory_map @ T_map_cam_flu
        pose = [*map(float, T[:3, 3]), *map(float, matrix_to_quat(T[:3, :3]))]
        said = "The image pose is <|3d_pose|> at ({}), quaternion_xyzw=({}).".format(
            ",".join(f"{v:+.2f}" for v in pose[:3]), ",".join(f"{v:+.4f}" for v in pose[3:]))
        goal = [float(v) for v in transform(self._memory.T_memory_map, np.asarray(goal_map, float)[None])[0]]
        return self._ask("coordinate", "Navigate", image=bgr, t_obs=t_obs, max_tokens=max_tokens, goal_xyz=goal, current_pose=pose,
                         localization_answer=said)

    def frontier(self, description: str, position_map: np.ndarray, max_tokens: int = 60) -> Answer:
        """Asks where to explore next after `ground` has found nothing."""
        from lingbot_navi.navigation_transformer.prompts import frontier_messages

        p = transform(self._memory.T_memory_map, np.asarray(position_map, float)[None])[0]
        return self._ask("grounding", description, max_tokens=max_tokens, more=frontier_messages([float(v) for v in p]))

    @property
    def _memory(self) -> ModelInput:
        if self._encoded is None:
            raise RuntimeError("encode a memory first")
        return self._encoded[0]

    @torch.inference_mode()
    def _ask(self, task: str, question: str, image=None, t_obs: float | None = None, max_tokens: int = 160, max_centers: int = 10, more=None,
             goal_xyz=None, current_pose=None, localization_answer=None) -> Answer:
        from lingbot_navi.navigation_transformer.generation import generate_joint
        from lingbot_navi.navigation_transformer.prompts import canonical_goal, encode_prompt, make_messages
        from PIL import Image

        m, scenes = self._memory, self._encoded[1]
        self.passes.clear()
        t0 = time.perf_counter()
        pil = None if image is None else Image.fromarray(np.ascontiguousarray(image[..., ::-1]))
        messages = make_messages(question, image=pil, task=task, goal_xyz=goal_xyz, current_pose=current_pose, localization_answer=localization_answer)
        messages += more or []
        inputs = encode_prompt(self.model, self.processor, messages, pil, max_context_tokens=self.adapter.max_context_tokens)
        t1 = time.perf_counter()
        r = generate_joint(self.adapter, **inputs, query_scene_indices=torch.tensor([0]), memory_xyz=None, memory_features=None,
                           block_cu_seqlens=None, scene_block_cu_seqlens=None, encoded_scenes=scenes, max_sampled_tokens=max_tokens,
                           max_centers=max_centers, viewpoint_grounding=[task == "grounding" and not more],
                           goal_xyz=None if goal_xyz is None else [canonical_goal(goal_xyz)],
                           initial_pose=None if current_pose is None else [current_pose])[0]
        t2 = time.perf_counter()
        T = m.T_map_memory
        yaw = np.arctan2(T[1, 0], T[0, 0])
        c = np.array(r.predicted_centers, float).reshape(-1, 3)
        v = np.array(r.predicted_viewpoints or [], float).reshape(-1, 5)
        pose = None
        if r.predicted_poses and task == "localization":
            pose = np.eye(4)
            pose[:3, :3], pose[:3, 3] = quat_to_matrix(r.predicted_poses[0][3:]), r.predicted_poses[0][:3]
            pose = T @ pose
        return Answer(task, question, m.t if t_obs is None else t_obs, m.version, r.generated_text, r.finish_reason, transform(T, c),
                      np.column_stack([transform(T, v[:, :3]), np.arctan2(v[:, 4], v[:, 3]) + yaw]), pose,
                      None if r.trajectory is None else transform(T, np.array(r.trajectory, float)),
                      dict(prompt_s=t1 - t0, decode_s=t2 - t1, prompt_tokens=int(inputs["prompt_input_ids"].shape[1]),
                           sampled=len(r.sampled_token_ids), forced=len(r.forced_token_ids),
                           passes=len(self.passes), prefill_s=self.passes[0][1], per_pass_s=float(np.median([s for _, s in self.passes[1:]] or [0.0]))), r)


class LatestOnlyWorker:
    """Runs a slow function in a thread. A new request replaces one that has not started; results are polled, never awaited."""

    def __init__(self, fn):
        self._fn, self._cv = fn, threading.Condition()
        self._job, self._result, self._id, self._stop = None, None, 0, False
        self.dropped = 0
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def submit(self, *args, **kw) -> int:
        with self._cv:
            self._id += 1
            self.dropped += self._job is not None
            self._job = (self._id, args, kw)
            self._cv.notify()
            return self._id

    def poll(self) -> tuple[int, object] | None:
        """(request id, result or exception) once, None while nothing new is ready."""
        with self._cv:
            r, self._result = self._result, None
            return r

    def close(self) -> None:
        with self._cv:
            self._stop = True
            self._cv.notify()

    def _loop(self) -> None:
        while True:
            with self._cv:
                self._cv.wait_for(lambda: self._job is not None or self._stop)
                if self._stop:
                    return
                (k, args, kw), self._job = self._job, None
            try:
                out = self._fn(*args, **kw)
            except Exception as e:  # noqa: BLE001 - reported to the caller through poll()
                out = e
            with self._cv:
                self._result = (k, out)
