"""将本地 XYZI 文件打包为离线 WebGL 查看器。"""

import argparse
import base64
import uuid
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument(
    "--height", type=float, default=0.433, help="雷达相对地面的高度，米"
)
parser.add_argument(
    "--sample", action="store_true", help="发布每 12 个点保留一个的预览"
)
args = parser.parse_args()
data = Path("cloud.dat").read_bytes()
if args.sample:
    data = b"".join(data[i : i + 8] for i in range(0, len(data), 96))
label = "办公室 · 抽样预览" if args.sample else "MID-360 · 本地采样"
template = Path("viewer.template").read_text()
page = (
    template.replace("SENSOR_HEIGHT", str(args.height))
    .replace("@@LABEL@@", label)
    .replace("@@ID@@", str(uuid.uuid4()))
)
path = Path("examples/office.html" if args.sample else "viewer.html")
path.write_bytes(page.encode().replace(b"@@DATA@@", base64.b64encode(data)))
