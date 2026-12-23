"""Local visual quality check. The full map data are never cropped."""

import numpy as np
from PIL import Image, ImageDraw, ImageFont


def preview(file, xyz, track, floor_z):
    rows = xyz[(xyz[:, 2] > floor_z + 0.18) & (xyz[:, 2] < floor_z + 2.4), :2]
    all_box = np.array([xyz[:, :2].min(0), xyz[:, :2].max(0)])
    # A thin set of far reflections in this capture obscures the route at full scale.
    # The overview on the right keeps the entire measured extent in view.
    center_box = np.percentile(rows, [0.5, 99.5], axis=0)
    center_box[0] = np.minimum(center_box[0], track[:, :2].min(0))
    center_box[1] = np.maximum(center_box[1], track[:, :2].max(0))
    image = Image.new("RGB", (1540, 1170), "#0d1f2a")
    draw = ImageDraw.Draw(image)

    def label(pos, text, size=20, fill="#dcf3f6"):
        draw.text(
            pos,
            text,
            font=ImageFont.load_default(size),
            fill=fill,
            stroke_width=1,
            stroke_fill="#0d1f2a",
        )

    def panel(box, left, top, w, h, detailed):
        lo, hi = box
        scale = np.min([float((w - 64) / (hi[0] - lo[0])), float((h - 56) / (hi[1] - lo[1]))])

        def pixel(p):
            return np.rint((p[:, :2] - (lo + hi) * 0.5) * [scale, -scale] + [w * 0.5, h * 0.5]).astype(
                "i4"
            )

        uv = pixel(rows)
        uv = uv[(uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)]
        counts = np.bincount(uv[:, 1] * w + uv[:, 0], minlength=w * h).reshape(h, w)
        bright = (1 - np.exp(-counts / 2.5)) ** 0.5
        rgb = np.array([16, 40, 53]) + bright[:, :, None] * np.array([61, 184, 170])
        image.paste(Image.fromarray(rgb.astype("u1")), (left, top))
        line = [tuple(pt) for pt in pixel(track) + [left, top]]
        draw.line(line, fill="#ff9e54", width=3 if detailed else 2)
        if detailed:
            for pt, color, name in [(line[-1], "#ffbd8b", "END"), (line[0], "#fff", "START")]:
                draw.ellipse((pt[0] - 6, pt[1] - 6, pt[0] + 6, pt[1] + 6), fill=color)
                label((pt[0] + 10, pt[1] - 10), name, 16, color)
        else:
            a, b = pixel(center_box) + [left, top]
            draw.rectangle([int(a[0]), int(b[1]), int(b[0]), int(a[1])], outline="#c8eeee", width=1)
        x0, y0 = left + 25, top + h - 20
        bar = 10 ** np.floor(np.log10(150 / scale))
        if bar * scale < 40:
            bar *= 5
        draw.line([(x0, y0), (x0 + bar * scale, y0)], fill="white", width=3)
        label((x0, y0 - 25), f"{bar:g} m", 16)

    label((30, 20), "G1   /   LIDAR", 28, "#51dece")
    label((255, 24), "Start-relative map     +X right    +Y up", 21)
    panel(center_box, 28, 76, 882, 1064, True)
    label((952, 90), "Full extent", 24)
    panel(all_box, 952, 142, 558, 570, False)
    label((952, 766), f"{len(xyz):,}    map points", 26, "#53dfd3")
    label((952, 817), f"{len(track):,}    scan poses", 26, "#ffb87f")
    for i, text in enumerate(
        [
            "Height shown above floor: 0.18 - 2.40 m",
            "Inset frame: 0.5 - 99.5 percentile plus route",
            "Orange: recorded sensor path",
            "No traversability or localization test",
        ]
    ):
        label((952, 906 + 44 * i), text, 20)
    image.save(file)
