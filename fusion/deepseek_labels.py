# /// script
# requires-python = ">=3.11"
# dependencies = ["pillow"]
# ///
"""只为人工复核生成候选像素。默认仅在本机预览，场地地图和地标目录均保持不变。"""

import argparse
import json
from pathlib import Path

from PIL import Image

import deepseek_points as ds

PROMPT = """逐张独立判断同一件物体的指定细节，仅在清晰可见时返回该细节的中心点。
若目标缺失、遮挡、模糊或存在多个无法区分的同类物体，返回 null。不要推断画面外的位置。
每张所见图像左上像素中心为 [0,0]，右下像素中心为 [1000,1000]，向右和向下为正方向。
按输入图号逐一作答，只输出 JSON，格式为 {"frames":{"图号":{"P1":[x,y]},"另一图号":{"P1":null}}}。
P1 的说明为 """


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def proposals(summary, reply):
    """只采纳所选图号的 P1。输出限定为二维候选，物体资料来自现场操作员。"""
    if not isinstance(reply, dict) or not isinstance(reply.get("frames"), dict):
        raise ValueError("模型响应缺少 frames 对象")
    x, y, right, bottom = summary["crop_xyxy"]
    views = []
    for f in summary["frames"]:
        record = reply["frames"].get(str(f))
        if record is None:
            continue
        if not isinstance(record, dict):
            raise ValueError(f"第 {f} 帧响应应包含 P1")
        xy = record.get("P1")
        if xy is None:
            continue
        if not (
            isinstance(xy, list)
            and len(xy) == 2
            and all(type(n) in (int, float) and 0 <= n <= 1000 for n in xy)
        ):
            raise ValueError(f"第 {f} 帧 P1 应为 null 或 [0,1000] 内的两个数")
        # 归一化端点代表首末像素中心。1000 必须映射到右端开区间的前一个像素。
        uv = [x + round(xy[0] * (right - x - 1) / 1000), y + round(xy[1] * (bottom - y - 1) / 1000)]
        views.append(dict(frame=f, uv=uv))
    result = {key: summary[key] for key in ("site", "map_id", "image_wh")}
    result["candidates"] = [dict(**summary["object"], views=views)] if views else []
    return result


def run(args):
    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    root = args.config.parent / cfg["frames"]
    name, feature = args.name.strip(), args.feature.strip()
    if not name or not feature:
        raise ValueError("请填写物体名称和可辨认的固定细节")
    if min(args.frames) < 1:
        raise ValueError("帧号从 1 开始")
    crops, size = {}, None
    for f in dict.fromkeys(args.frames):
        with Image.open(root / f"{f:04d}.jpg") as im:
            size = size or im.size
            if im.size != size:
                raise ValueError(f"第 {f} 帧尺寸不同，工作台只能接收同一尺寸的照片")
            box = args.crop or [0, 0, *size]
            x, y, right, bottom = box
            if not (0 <= x < right <= size[0] and 0 <= y < bottom <= size[1]):
                raise ValueError(f"裁剪范围应在 {size[0]}×{size[1]} 原图内")
            out = args.out / f"crop_{f:04d}.jpg"
            out.parent.mkdir(parents=True, exist_ok=True)
            im.crop(box).convert("RGB").save(out, format="JPEG", quality=97)
            crops[f] = out.read_bytes()

    target = dict(id=args.id or name, name=name, feature=feature, region=args.region, aliases=args.alias)
    text = PROMPT + json.dumps({"物体": name, "细节": feature}, ensure_ascii=False)
    summary = dict(
        site=cfg["site"],
        map_id=cfg["map_id"],
        image_wh=list(size),
        crop_xyxy=box,
        frames=list(crops),
        object=target,
        text=text,
        endpoint=ds.URL,
        model=ds.MODEL,
    )
    write(args.out / "request_summary.json", summary)
    if not args.send_to_deepseek:
        print(f"仅本地预览 {len(crops)} 张照片，未联网。请核对 {args.out} 中的裁剪和说明。")
        return None
    body = ds.payload(crops, text)
    response = ds.request(body)
    result = proposals(summary, response["reply"])
    write(args.out / "proposals.json", result)
    print(
        "待核对选点",
        sum(len(c["views"]) for c in result["candidates"]),
        "个，已写入",
        args.out / "proposals.json",
    )
    return result


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    p.add_argument("config", type=Path)
    p.add_argument("--out", type=Path, required=True, help="独立的预览与候选输出目录")
    p.add_argument("--frames", nargs="+", type=int, required=True, help="从 1 开始的原始帧号")
    p.add_argument("--name", required=True, help="物体名称")
    p.add_argument("--feature", required=True, help="选择同一固定细节")
    p.add_argument("--region", default="", help="本地区域名")
    p.add_argument("--alias", action="append", default=[], help="可多次指定")
    p.add_argument("--id", help="候选编号，默认为物体名称")
    p.add_argument(
        "--crop",
        type=int,
        nargs=4,
        metavar=("LEFT", "TOP", "RIGHT", "BOTTOM"),
        help="原图整像素范围，右下界不含。省略则选完整帧",
    )
    p.add_argument(
        "--send-to-deepseek",
        action="store_true",
        help="明确同意把选定照片、图号、物体及细节说明发送给 DeepSeek 官方接口",
    )
    return p.parse_args(argv)


if __name__ == "__main__":
    try:
        run(parse_args())
    except (ValueError, OSError, RuntimeError, ImportError, KeyError, IndexError) as e:
        raise SystemExit(f"预标注未完成。{e}") from None
