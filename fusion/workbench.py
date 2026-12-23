# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy", "pillow"]
# ///
"""Site-specific offline semantic landmark tooling."""

import argparse
import json
from pathlib import Path

from sitefusion.catalog import Catalog
from sitefusion.data import Dataset
from sitefusion.geometry import normalise_views, suggest
from sitefusion.poi import lookup
from sitefusion.server import serve


def main():
    p = argparse.ArgumentParser(description="雷达底图与手机视频地标复核")
    p.add_argument("config", type=Path)
    p.add_argument("--out", type=Path, help="使用独立的档案目录")
    commands = p.add_subparsers(dest="command", required=True)
    commands.add_parser("check")
    commands.add_parser("paint")
    inbox = commands.add_parser("import-proposals")
    inbox.add_argument("file", type=Path)
    start = commands.add_parser("serve")
    start.add_argument("--port", type=int, default=0)
    start.add_argument("--open", action="store_true")
    guess = commands.add_parser("suggest")
    guess.add_argument("frame", type=int)
    guess.add_argument("u", type=float)
    guess.add_argument("v", type=float)
    query = commands.add_parser("lookup")
    query.add_argument("name")
    args = p.parse_args()
    ds = Dataset(args.config)
    if args.command == "paint":
        from sitefusion.paint import paint

        print(json.dumps(paint(ds, args.out or ds.out), ensure_ascii=False, indent=2))
        return
    if args.command == "suggest":
        views = normalise_views(
            ds, [dict(frame=args.frame, uv=[args.u, args.v], state="accepted", source="manual")]
        )
        print(json.dumps(suggest(ds, views), ensure_ascii=False, indent=2))
        return
    cat = Catalog(ds, args.out)
    if args.command == "import-proposals":
        from sitefusion.data import read_json
        from sitefusion.proposals import ingest

        print("已导入待核对候选", len(ingest(cat, read_json(args.file))))
        return
    if args.command == "serve":
        serve(cat, args.port, args.open)
        return
    if args.command == "lookup":
        print(json.dumps(lookup(cat.read()["objects"], args.name), ensure_ascii=False, indent=2))
        return
    from PIL import Image

    for i in range(ds.n):
        with Image.open(ds.frame_path(i + 1)) as im:
            if im.size != (ds.w, ds.h):
                raise ValueError(f"第 {i + 1} 帧图片尺寸变化，像素无法对应")
            im.verify()
    info = ds.describe()
    print(info["title"], ds.n, "帧，可选", int(ds.ok.sum()), "帧，雷达", len(ds.xyz), "点")
    print("档案", cat.file)
    for obj in cat.read()["objects"]:
        print(obj["status"], obj["region"], obj["name"], obj["surface_xyz_m"])


if __name__ == "__main__":
    main()
