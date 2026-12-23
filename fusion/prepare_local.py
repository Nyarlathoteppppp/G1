"""Extract LingBot-Navi LocalPlanner assets with Python stdlib. Only --download uses curl."""

import argparse
import json
import re
import shutil
import struct
import subprocess
from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

BASE = "https://www.modelscope.cn/models/Robbyant/lingbot-navi/resolve/master"
MODEL = "navigation_transformer/model.safetensors"
AUX = (
    "navigation_transformer/config.json",
    "navigation_transformer/processor_config.json",
    "local_planner/checkpoint.pt",
)
CURL = ["curl", "-q", "-fsSL"]


def visual_plan(raw):
    """Rebase visual tensors. Spans use absolute file offsets and an exclusive end."""
    entries = sorted(
        (v["data_offsets"][0], k, v) for k, v in json.loads(raw).items() if k.startswith("model.visual.")
    )
    if not entries:
        raise ValueError("没有找到 model.visual.* 权重")
    base = 8 + len(raw)
    tensors, spans = {}, []
    size = 0
    for start, key, tensor in entries:
        end = tensor["data_offsets"][1]
        if start < 0 or end < start or (spans and start + base < spans[-1][1]):
            raise ValueError(f"视觉张量偏移错误或重叠 {key}")
        tensors[key] = dict(tensor, data_offsets=[size, size + end - start])
        size += end - start
        if spans and spans[-1][1] == base + start:
            spans[-1] = (spans[-1][0], base + end)
        else:
            spans.append((base + start, base + end))
    payload = json.dumps(tensors, separators=(",", ":")).encode()
    payload += b" " * (-len(payload) % 8)
    return struct.pack("<Q", len(payload)) + payload, spans


def copy_exact(stream, out, length):
    while length:
        chunk = stream.read(min(length, 1024 * 1024))
        if not chunk:
            raise EOFError(f"数据提前结束，缺少 {length} 字节")
        out.write(chunk)
        length -= len(chunk)


def range_headers(stream, start, end):
    """Inspect the final HTTP response before writing any body to disk."""
    while True:
        status = stream.readline().split()
        if len(status) < 2 or not status[0].startswith(b"HTTP/"):
            raise ValueError("curl 未返回 HTTP 响应头，请查看上方报错")
        code = int(status[1])
        headers = {}
        while True:
            line = stream.readline()
            if not line:
                raise EOFError("HTTP 响应头不完整")
            if not line.strip():
                break
            name, _, value = line.partition(b":")
            headers[name.lower()] = value.strip()
        if not (100 <= code < 200 or 300 <= code < 400):
            break
    if code != 206:
        raise ValueError(f"服务器返回 HTTP {code}，需要 206，已停止下载")
    match = re.fullmatch(rb"bytes (\d+)-(\d+)/(\d+)", headers.get(b"content-range", b""), re.I)
    if not match or (int(match[1]), int(match[2])) != (start, end - 1) or int(match[3]) < end:
        raise ValueError("服务器返回的 Content-Range 与请求不符，已停止下载")
    return int(match[3])


def transfer(model_dir, start, end, out):
    """Stream [start, end) of the original model. Return its full size."""
    if model_dir is not None:
        path = model_dir / MODEL
        with path.open("rb") as stream:
            stream.seek(start)
            copy_exact(stream, out, end - start)
        return path.stat().st_size

    # The public 302 body exceeds the initial 8-byte range. curl --max-filesize
    # would reject that redirect. Read headers first, with body bounded by a pipe.
    cmd = CURL + [
        "--suppress-connect-headers",
        "--no-buffer",
        "--dump-header",
        "-",
        "--range",
        f"{start}-{end - 1}",
        f"{BASE}/{MODEL}",
    ]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as proc:
        try:
            total = range_headers(proc.stdout, start, end)
            copy_exact(proc.stdout, out, end - start)
            if proc.stdout.read(1):
                raise ValueError("响应超过请求区间，已停止下载")
            if proc.wait():
                raise subprocess.CalledProcessError(proc.returncode, cmd)
            return total
        finally:
            if proc.poll() is None:
                proc.kill()


def prepare(model_dir, out):
    if out.exists():
        raise FileExistsError(f"输出目录已存在，需指定新目录 {out}")
    size, raw = BytesIO(), BytesIO()
    total = transfer(model_dir, 0, 8, size)
    (length,) = struct.unpack("<Q", size.getvalue())
    if not 0 < length <= total - 8:
        raise ValueError("无效的 safetensors 文件头，请确认源文件完整且不是 Git LFS 指针")
    transfer(model_dir, 8, 8 + length, raw)
    header, spans = visual_plan(raw.getvalue())
    if spans[-1][1] > total:
        raise ValueError("视觉数据超出原始文件，源文件不完整")
    out.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=out.parent) as tmp:
        root = Path(tmp)
        (root / "navigation_transformer").mkdir()
        (root / "local_planner").mkdir()
        with (root / MODEL).open("wb") as target:
            target.write(header)
            for start, end in spans:
                transfer(model_dir, start, end, target)
        for name in AUX:
            if model_dir is None:
                subprocess.run(CURL + ["--output", str(root / name), f"{BASE}/{name}"], check=True)
            else:
                shutil.copyfile(model_dir / name, root / name)
        root.rename(out)
    return {
        "tensors": len(json.loads(header[8:])),
        "spans": len(spans),
        "visual_bytes": (out / MODEL).stat().st_size,
        "all_bytes": sum((out / name).stat().st_size for name in (MODEL, *AUX)),
    }


def main():
    parser = argparse.ArgumentParser(description="提取官方局部规划器需要的视觉权重、配置和规划头")
    source = parser.add_mutually_exclusive_group()
    source.add_argument(
        "--model-dir",
        type=Path,
        default=Path("ckpts/lingbot-navi"),
        help="本地完整模型根目录，默认 ckpts/lingbot-navi",
    )
    source.add_argument(
        "--download", action="store_true", help="改用 ModelScope 公开分段下载，需要 curl"
    )
    parser.add_argument(
        "--out", required=True, type=Path, help="新目录，后续传给 edge_replay.py --weights"
    )
    args = parser.parse_args()
    try:
        result = prepare(None if args.download else args.model_dir, args.out)
    except (OSError, EOFError, ValueError, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
    print(args.out, json.dumps(result))


if __name__ == "__main__":
    main()
