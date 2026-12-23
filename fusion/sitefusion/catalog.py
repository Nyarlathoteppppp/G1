"""Local records and map-scoped queries. No network or motion APIs."""

import json
import threading
import uuid
from pathlib import Path

from .data import read_json
from .geometry import fit, normalise_views, reviewed


def encode(data):
    return (json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False) + "\n").encode("utf-8")


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(encode(data))
    tmp.replace(path)


def source_objects(ds):
    if "initial_objects" not in ds.cfg:
        return []
    entries = read_json(ds.path("initial_objects"))
    result = []
    for row in entries:
        area, _, name = row["name"].rpartition(" · ")
        views = [dict(frame=f, uv=[u, v], state="accepted", source="manual") for f, u, v in row["views"]]
        result.append(
            dict(
                id=row["id"],
                region=area,
                name=name,
                feature=row["feature"],
                aliases=row.get("aliases", []),
                views=views,
                status="draft",
            )
        )
    return result


def build(ds, raw, ident):
    status = raw.get("status", "draft")
    if status not in {"draft", "reviewed", "archived"}:
        raise ValueError("请选择草稿、已复核或已归档")
    name = raw["name"].strip()
    if not name:
        raise ValueError("请填写名称")
    aliases = raw.get("aliases", [])
    if not isinstance(aliases, list):
        raise ValueError("别名应为名称列表")
    aliases = list(dict.fromkeys(a.strip() for a in aliases if a.strip() and a.strip() != name))
    views = normalise_views(ds, raw["views"])
    error = None
    try:
        result = fit(ds, views)
    except ValueError as exc:
        # An object in an older clip may have been moved before the LiDAR scan.
        # Keep the photo evidence without inventing a corresponding surface.
        if status == "reviewed":
            raise
        result, error = None, str(exc)
    if status == "reviewed":
        reviewed(views, result, ds)
    return dict(
        id=ident,
        name=name,
        region=raw.get("region", "").strip(),
        aliases=aliases,
        feature=raw.get("feature", "").strip(),
        status=status,
        views=views,
        fit=result,
        fit_error=error,
        surface_xyz_m=result["xyz"] if result else None,
        navigation_goal=None,
    )


class Catalog:
    def __init__(self, ds, out=None):
        self.ds = ds
        self.out = Path(out) if out else ds.out
        self.file = self.out / "catalog.json"
        self.lock = threading.RLock()
        self.meta = dict(
            site=ds.cfg["site"],
            map_id=ds.cfg["map_id"],
            title=ds.cfg["title"],
            units="m",
            axis="z_up",
            role="landmark_review",
            navigation_goal=None,
        )
        if not self.file.exists():
            initial = [build(ds, row, row["id"]) for row in source_objects(ds)]
            write_json(self.file, dict(**self.meta, objects=initial))
        self.read()

    def read(self):
        doc = read_json(self.file)
        if any(doc[k] != self.meta[k] for k in ("site", "map_id")):
            raise ValueError("此目录属于不同场地或底图版本，请为新地图指定单独的输出目录")
        return doc

    def save(self, raw):
        with self.lock:
            doc = self.read()
            ident = raw.get("id") or ""
            obj = build(self.ds, raw, ident or uuid.uuid4().hex)
            if not ident:
                doc["objects"].append(obj)
            else:
                pos = next((i for i, v in enumerate(doc["objects"]) if v["id"] == ident), None)
                if pos is None:
                    raise ValueError("此编号不在当前场地目录，请新建地标或重新加载")
                doc["objects"][pos] = obj
            write_json(self.file, doc)
            return obj
