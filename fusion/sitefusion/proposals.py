"""Offline interchange. Image-model output is suggestions, never a human observation."""

from .catalog import build, write_json


def ingest(catalog, inbox):
    ds = catalog.ds
    if (inbox["map_id"], inbox["site"]) != (ds.cfg["map_id"], ds.cfg["site"]):
        raise ValueError("照片批次或雷达底图不一致")
    if inbox["image_wh"] != [ds.w, ds.h]:
        raise ValueError("模型返回坐标使用的图片尺寸与当前照片不一致")
    with catalog.lock:
        doc = catalog.read()
        ids = {o["id"] for o in doc["objects"]}
        additions = []
        for item in inbox["candidates"]:
            ident = "proposal-" + item["id"]
            if ident in ids:
                raise ValueError(f"候选 {ident} 已经存在，请在工作台核对")
            rows = [
                dict(frame=v["frame"], uv=v["uv"], source="imported", state="pending")
                for v in item["views"]
                if v.get("uv") is not None
            ]
            if not rows:
                continue
            new = dict(
                name=item["name"],
                region=item.get("region", ""),
                feature=item.get("feature", ""),
                aliases=item.get("aliases", []),
                views=rows,
                status="draft",
            )
            additions.append(build(ds, new, ident))
            ids.add(ident)
        if additions:
            doc["objects"].extend(additions)
            write_json(catalog.file, doc)
        return additions
