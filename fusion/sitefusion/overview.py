"""Render merged LiDAR colour coverage without embedding photos or site metadata."""

import argparse
import colorsys
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from plyfile import PlyData
from scipy.ndimage import distance_transform_edt

from .data import read_json

BACKGROUND = (7, 21, 32)
INK = "#eef6fd"
MUTED = "#abc3d4"
RULE = "#2b485a"
LIDAR = (133, 168, 204)
PALETTE = [
    (69, 237, 207),
    (255, 178, 75),
    (189, 163, 255),
    (255, 135, 175),
    (150, 227, 91),
    (101, 198, 255),
    (255, 110, 85),
    (255, 234, 127),
]


def colours(groups):
    """Index zero is reserved for uncoloured rows."""
    values = [LIDAR, *PALETTE[:groups]]
    for i in range(len(PALETTE), groups):
        rgb = colorsys.hsv_to_rgb((i * 0.618034) % 1, 0.60, 1.0)
        values.append(tuple(round(c * 255) for c in rgb))
    return values


def projection(rows, groups, width, height):
    """Return row density and dominant colour source for each equal-scale XY bin."""

    def centred(axis):
        values = rows[axis].astype(float)
        return values - (values.min() + values.max()) / 2

    x, y = centred("x"), centred("y")
    step = max(np.ptp(x) / (width - 1), np.ptp(y) / (height - 1))
    # A single vertical column has no horizontal extent. Centre it in the plot.
    if step:
        x /= step
        y /= step
    col = np.rint((width - 1) / 2 + x).astype(np.intp)
    line = np.rint((height - 1) / 2 - y).astype(np.intp)
    bins = line * width + col
    density = np.bincount(bins, minlength=height * width).reshape(height, width)

    # Group by projected bin AND source. Ignore placeholders in this vote.
    # More rows win, with lower clip_id as a stable tie-breaker.
    mask = rows["has_rgb"] == 1
    stride = groups + 1
    keys, counts = np.unique(
        bins[mask] * stride + rows["clip_id"][mask], return_counts=True
    )
    pixel, source = np.divmod(keys, stride)
    scores = np.zeros(density.size, dtype=np.intp)
    np.maximum.at(scores, pixel, counts * stride - source)
    return density, (-scores % stride).reshape(height, width)


def top_view(rows, palette, width, height):
    density, source = projection(rows, len(palette) - 1, width, height)
    # Expand the display footprint of sparse scans. The report uses original row counts.
    radius = int(1 + 8 / (1 + np.sqrt(len(rows) / 1000)))
    # Only fill empty bins. Adjacent measured bins keep their own source, even
    # when another group has denser observations in their immediate vicinity.
    distance, near = distance_transform_edt(density == 0, return_indices=True)
    light = 1 - np.exp(-density / 5)
    alpha = np.where(source, 0.65 + 0.35 * light, 0.30 + 0.70 * light)
    pixels = np.array(BACKGROUND) + alpha[..., None] * (
        np.asarray(palette)[source] - BACKGROUND
    )
    output = pixels.astype("u1")[tuple(near)]
    output[distance > radius] = BACKGROUND
    return Image.fromarray(output)


def typeface(font, index, language):
    if font:
        return lambda size: ImageFont.truetype(str(font), size, index=index)
    for path, face in (
        ("/System/Library/Fonts/Hiragino Sans GB.ttc", 2),
        ("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc", 2),
        ("C:/Windows/Fonts/msyhbd.ttc", 0),
    ):
        if Path(path).is_file():
            return lambda size: ImageFont.truetype(path, size, index=face)
    if language == "en":
        return lambda size: ImageFont.load_default(size=size)
    raise ValueError("请用 --font 指定中文字体文件，或用 --language en 输出英文版")


def render(merged, out, *, language="zh", font=None, font_index=0):
    """Render one top view and a numbered breakdown for every input group."""
    merged, out = Path(merged), Path(out)
    report = read_json(merged / "fusion.json")
    if not report["colored_points"]:
        # merge_sites writes only the report if there is no supported colour.
        raise ValueError("没有点取得多视角颜色，合并目录未生成 fused.ply")
    rows = PlyData.read(str(merged / "fused.ply"))["vertex"].data
    clips = report["clips"]
    counts = np.bincount(rows["clip_id"], minlength=len(clips) + 1)
    total = len(rows)
    matched = np.count_nonzero(rows["has_rgb"])
    if (
        total != report["lidar_points"]
        or matched != report["colored_points"]
        or not np.array_equal(rows["has_rgb"], rows["clip_id"] > 0)
        or not np.array_equal(counts[1:], [c["retained_points"] for c in clips])
    ):
        raise ValueError("fused.ply 与 fusion.json 的着色来源或点数不一致")
    eligible = sum(c["eligible_frames"] for c in clips)
    frames = sum(c["frames"] for c in clips)
    palette = colours(len(clips))
    image = Image.new("RGB", (1830, 946 + 124 * ((len(clips) + 1) // 2)), BACKGROUND)
    draw = ImageDraw.Draw(image)
    face = lru_cache(maxsize=None)(typeface(font, font_index, language))

    def tr(zh, en):
        return en if language == "en" else zh

    def label(x, y, text, size, colour=INK, align="lm", space=None):
        length = face(size).getlength(text)
        if space and length > space:
            size = int(size * space / length)
        draw.text((x, y), text, fill=colour, font=face(size), anchor=align)

    image.paste(top_view(rows, palette, 1140, 792), (30, 104))
    label(44, 60, tr("雷达点云着色覆盖", "LiDAR colour coverage"), 48)
    label(1160, 60, tr("俯视投影", "Top view"), 31, MUTED, "rm")
    draw.line((1204, 46, 1204, 892), RULE, 2)
    left, right = 1262, 1774
    label(left, 70, tr("雷达点总数", "LiDAR points"), 34)
    label(left, 157, f"{total:,}", 75, INK, space=510)
    label(left, 268, tr("多视角着色", "Multi-view colour"), 34)
    label(right, 268, f"{matched / total:.1%}", 44, INK, "rm")
    label(left, 337, f"{matched:,}", 56, INK, space=510)
    start = left
    for i, end in enumerate(np.cumsum(counts[1:]), 1):
        stop = left + round((right - left) * end / total)
        if stop > start:
            draw.rectangle((start, 405, stop - 1, 433), fill=palette[i])
        start = stop
    if start < right:
        draw.rectangle((start, 405, right - 1, 433), fill=LIDAR)
    draw.ellipse((left, 477, left + 24, 501), fill=LIDAR)
    label(left + 42, 489, tr("未着色", "Uncoloured"), 32, LIDAR)
    label(right, 489, f"{total - matched:,}", 36, LIDAR, "rm", 253)
    draw.line((left, 562, right, 562), RULE, 2)
    label(left, 637, tr("合格帧 / 输入帧", "Eligible / input frames"), 33)
    label(left, 712, f"{eligible:,} / {frames:,}", 54, INK, space=510)
    label(left, 833, tr("输入组数", "Input groups"), 33, MUTED)
    label(right, 833, f"{len(clips):,}", 43, INK, "rm")
    draw.line((44, 923, 1786, 923), RULE, 2)
    for i, clip in enumerate(clips):
        source = clip["clip_id"]
        x, y = 45 + 910 * (i % 2), 998 + 124 * (i // 2)
        colour = palette[source]
        draw.ellipse((x, y - 14, x + 28, y + 14), fill=colour)
        label(x + 44, y, f"#{source:02d}", 35, colour, space=120)
        n = f"{counts[source]:,}"
        label(x + 186, y, tr(f"{n} 点", f"{n} points"), 36, colour, space=328)
        ratio = f"{clip['eligible_frames']:,} / {clip['frames']:,}"
        label(x + 840, y, tr(f"{ratio} 帧", f"{ratio} frames"), 29, MUTED, "rm", 300)
    out.parent.mkdir(parents=True, exist_ok=True)
    image.save(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "merged", type=Path, help="Directory containing fusion.json and fused.ply"
    )
    parser.add_argument("--out", type=Path, required=True, help="Output PNG file")
    parser.add_argument("--language", choices=("zh", "en"), default="zh")
    parser.add_argument("--font", type=Path, help="Optional TTF, OTF or TTC font file")
    parser.add_argument(
        "--font-index", type=int, default=0, help="Face index in a collection"
    )
    render(**vars(parser.parse_args()))


if __name__ == "__main__":
    main()
