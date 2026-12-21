"""Read-only map catalog. Nothing supplied by HTTP is passed to ssh or the filesystem."""

import base64
import ipaddress
import json
import shlex
import subprocess
from urllib.parse import urlsplit

REMOTE = """
from pathlib import Path
import base64,json,yaml
root=Path.home()/'ROSCAR-maps'
remaining=16*1024*1024
for f in sorted(root.rglob('*.yaml'),reverse=True):
    try:
        if f.is_symlink() or not f.resolve().is_relative_to(root.resolve()) or f.stat().st_size>8192:continue
        cfg=yaml.safe_load(f.read_text())
        img=(f.parent/cfg['image']).resolve()
        if img.parent!=f.parent.resolve() or img.suffix.lower() not in ('.pgm','.png'):continue
        size=img.stat().st_size
        if size>remaining:print(json.dumps({'limited':True}));break
        remaining-=size
        cfg['image']=img.name
        print(json.dumps(dict(name=str(f.relative_to(root).with_suffix('')),config=cfg,
             image=base64.b64encode(img.read_bytes()).decode(),pcd=f.with_suffix('.pcd').is_file())))
    except (KeyError,ValueError,TypeError,OSError,yaml.YAMLError):continue
"""


def read_vehicle(url):
    host = ipaddress.IPv4Address(urlsplit(url).hostname)
    if not host.is_private:
        raise ValueError("需要车端内网地址")
    output = subprocess.check_output(
        [
            "ssh",
            "-T",
            "-oBatchMode=yes",
            "-oStrictHostKeyChecking=yes",
            "-oConnectTimeout=4",
            f"wheeltec@{host}",
            "python3 -c " + shlex.quote(REMOTE),
        ],
        timeout=10,
    )
    for line in output.splitlines():
        entry = json.loads(line)
        if entry.get("limited"):
            raise ValueError("地图总量超过 16 MiB")
        yield entry["name"], entry["config"], base64.b64decode(entry["image"]), entry["pcd"]
