"""Directories of stored maps.

Every map lies in a subdirectory of its own, which is never changed after it has been written. `maps.json` names those that
count and is replaced at once. So a process that is killed at any moment, or a battery that is pulled out, leaves the old state
or the new one, never half of one. There is more than one map as long as the robot has not been recognised in the others.
"""
from __future__ import annotations

import json
import os
import re
import secrets
import shutil
from pathlib import Path

INDEX = "maps.json"
_OURS = re.compile(r"map_[0-9a-f]{16}_[0-9a-f]{16}")


def new_name(frame: str) -> str:
    """Subdirectory for a map whose frame has this name."""
    return f"map_{frame}_{secrets.token_hex(8)}"


def is_name(text: str) -> bool:
    return _OURS.fullmatch(text) is not None


def read_index(path: str | Path) -> dict:
    """`home`: name of the frame that coordinates refer to. `maps`: a list of `name`, the subdirectory, and `library`, another
    directory in which this map is kept for good, or None. The map that was running when they were written comes first."""
    path = Path(path)
    try:
        return json.loads((path / INDEX).read_text())
    except FileNotFoundError:                    # written before there was an index
        old = [d for d in (path, *sorted(path.glob("aside_*"))) if (d / "grid.npz").exists()]
        return {"home": None, "maps": [{"name": str(d.relative_to(path)), "library": None} for d in old]}


def write_index(path: Path, home: str, maps: list[dict]) -> None:
    """Makes these maps the content of the directory, and removes the ones that they replace."""
    maps = [m for m in maps if (path / m["name"]).is_dir()]
    tmp = path / f"{INDEX}.tmp"
    tmp.write_text(json.dumps({"version": 2, "home": home, "maps": maps}, indent=1))
    sync(tmp)
    tmp.replace(path / INDEX)
    sync(path)
    for d in path.iterdir():
        if is_name(d.name) and all(d.name != m["name"] for m in maps):
            shutil.rmtree(d, ignore_errors=True)


def put_away(path: str | Path) -> Path:
    """Renames a directory that does harm, so that no process uses it again but its content can be looked at."""
    path = Path(path).resolve()
    return path.rename(path.with_name(f"{path.name}_failed_{secrets.token_hex(3)}"))


def keep_earlier(path: str | Path) -> Path | None:
    """Renames the maps of an earlier run to `<name>_before`, because this one is going to replace them. Those that had been
    there under this name are removed. Returns None when there was nothing to keep."""
    path = Path(path).resolve()
    if not read_index(path)["maps"]:
        return None
    kept = path.with_name(f"{path.name}_before")
    if (kept / INDEX).exists():
        shutil.rmtree(kept)
    return path.rename(kept.with_name(f"{kept.name}_{secrets.token_hex(3)}") if kept.exists() else kept)


def sync(path: Path) -> None:
    """Waits until a file or directory is on the disk. Without it the index could survive a power cut and the maps not."""
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)
