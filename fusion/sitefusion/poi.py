"""Read-only semantic handoff and name lookup, standard-library Python only."""

import argparse
import json
from pathlib import Path


def key(s):
    return "".join(s.casefold().split())


def lookup(records, query):
    q = key(query)
    matches = []
    if q:
        for obj in records:
            if obj["status"] != "reviewed":
                continue
            names = [obj["name"], *obj["aliases"]]
            terms = names + [obj["region"] + n for n in names]
            if q in map(key, terms):
                matches.append(
                    {k: obj[k] for k in ("id", "region", "name", "aliases", "feature", "surface_xyz_m")}
                )
    return {"matches": matches, "navigation_goal": None}


def publish(catalogs):
    map_ids = {c["map_id"] for c in catalogs}
    if len(map_ids) != 1:
        raise ValueError("底图不同，不能把不同坐标系的地标汇总到一起")
    if len({c["site"] for c in catalogs}) != len(catalogs):
        raise ValueError("同一采集批次只能导入一次")
    records = []
    for doc in catalogs:
        if doc.get("units") != "m" or doc.get("axis") != "z_up":
            raise ValueError("只汇总米制、Z 轴向上的地标")
        for item in doc["objects"]:
            if item["status"] != "reviewed":
                continue
            if (
                item["fit"] is None
                or item["fit"]["used"] < 2
                or item["surface_xyz_m"] != item["fit"]["xyz"]
            ):
                raise ValueError("复核记录和拟合落点不一致，请在工作台重新核对")
            # A saved fit can be stale after editing the exported observations.
            frames = {
                v["frame"]
                for v in item.get("views", [])
                if v["state"] == "accepted" and v["source"] in ("manual", "corrected")
            }
            if len(frames) != item["fit"]["used"]:
                raise ValueError("独立人工标记的帧数与拟合记录不符，请在工作台重新复核")
            fields = ("name", "aliases", "region", "feature", "surface_xyz_m", "status")
            obj = {k: item[k] for k in fields}
            obj.update(
                id=doc["site"] + "/" + item["id"],
                source_site=doc["site"],
                lidar_row=item["fit"]["lidar_row"],
                warnings=item["fit"]["warnings"],
                role="surface_reference",
                navigation_goal=None,
            )
            records.append(obj)
    return dict(
        map_id=catalogs[0]["map_id"],
        units="m",
        axis="z_up",
        role="surface_reference_only",
        objects=records,
        navigation_goal=None,
    )


def main():
    p = argparse.ArgumentParser(description="离线地标检索，保留全部同名项，绝不输出运动目标")
    modes = p.add_subparsers(dest="op", required=True)
    export = modes.add_parser("export")
    export.add_argument("catalog", type=Path, nargs="+")
    export.add_argument("--out", type=Path, required=True)
    find = modes.add_parser("lookup")
    find.add_argument("bundle", type=Path)
    find.add_argument("query")
    args = p.parse_args()
    if args.op == "export":
        if any(f.resolve() == args.out.resolve() for f in args.catalog):
            p.error("导出的精简索引不能覆盖原始标注")
        result = publish([json.loads(f.read_text(encoding="utf-8")) for f in args.catalog])
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(
            json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8"
        )
        print(f"已输出 {len(result['objects'])} 个复核地标，未包含图像和停靠点")
    else:
        doc = json.loads(args.bundle.read_text(encoding="utf-8"))
        answer = lookup(doc["objects"], args.query)
        answer["map_id"] = doc["map_id"]
        print(json.dumps(answer, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
