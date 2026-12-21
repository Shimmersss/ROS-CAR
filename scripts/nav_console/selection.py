"""Jetson Demo map override. Loading an invalid selection must fail closed."""

import hashlib
import json
import math
import os
import re
import tempfile
from pathlib import Path

import yaml
from PIL import Image

ROOT = Path.home() / "ROSCAR-maps"
CONFIG = Path.home() / ".config/roscar"
CHOICE = CONFIG / "navigation-map.json"


def bundle(name):
    if not isinstance(name, str) or not re.fullmatch(r"[\w-]+(?:/[\w-]+)*", name):
        raise ValueError("地图名称无效")
    paths = [(ROOT / name).with_suffix(ext) for ext in (".yaml", ".pgm", ".pcd")]
    for f in paths:
        if not f.is_file() or f.resolve() != f or not f.stat().st_size:
            raise ValueError("地图文件不完整或路径异常")
    meta, image, cloud = paths
    c = yaml.safe_load(meta.read_text())
    if (
        not isinstance(c, dict)
        or c.get("image") != image.name
        or not 0 < float(c["resolution"]) < 10
        or len(c["origin"]) != 3
        or not all(math.isfinite(x) for x in c["origin"])
    ):
        raise ValueError("地图元数据异常")
    with Image.open(image) as im:
        if im.format != "PPM" or im.mode != "L" or im.width * im.height > 16000000:
            raise ValueError("栅格格式异常")
        im.load()
    with cloud.open("rb") as f:
        header = {}
        for _ in range(30):
            line = f.readline(1024).decode("ascii").strip().split()
            if line:
                header[line[0]] = line[1:]
            if line[:1] == ["DATA"]:
                break
        n = int(header["POINTS"][0])
        if (
            n <= 0
            or header["FIELDS"] != ["x", "y", "z"]
            or header["SIZE"] != ["4"] * 3
            or header["TYPE"] != ["F"] * 3
            or header["DATA"] != ["binary"]
            or cloud.stat().st_size - f.tell() != 12 * n
        ):
            raise ValueError("点云格式或长度异常")
    h = hashlib.sha256()
    for path in paths:
        with path.open("rb") as f:
            for block in iter(lambda: f.read(262144), b""):
                h.update(block)
    return meta, h.hexdigest()


def selected():
    if CHOICE.exists():
        return json.loads(CHOICE.read_text())["name"]
    env = CONFIG / "robot.env"
    if env.exists():
        for line in env.read_text().splitlines():
            if line.startswith("NAV_MAP="):
                path = Path(line.split("=", 1)[1].strip().strip('"').strip("'"))
                if path.is_relative_to(ROOT):
                    return str(path.relative_to(ROOT).with_suffix(""))
    return None


def select(name):
    _, digest = bundle(name)
    with tempfile.NamedTemporaryFile("w", dir=CONFIG, delete=False) as f:
        try:
            json.dump(dict(name=name, digest=digest), f)
            f.flush()
            os.fsync(f.fileno())
            os.replace(f.name, CHOICE)
        finally:
            Path(f.name).unlink(missing_ok=True)


def resolve():
    entry = json.loads(CHOICE.read_text())
    path, digest = bundle(entry["name"])
    if entry["digest"] != digest:
        raise ValueError("地图内容已更改，请重新选择")
    return path


if __name__ == "__main__":
    print(resolve())
