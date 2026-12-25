#!/usr/bin/env python3
"""Stage chassis sources: WHEELTEC originals (kept outside Git) + our patch + the MIT serial library.

WHEELTEC grants no redistribution licence, so its two packages come from a local copy of the vendor
archive. Every original and patched file is checked against SOURCE_MANIFEST.json before a build.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = 'JP6.2_wheeltec_ros2_src_20260903'
PACKAGES = ('wheeltec_robot_msg', 'turn_on_wheeltec_robot')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def prepare(dest, vendor, root=ROOT):
    tree = root / 'ros2_ws/src/chassis_vendor'
    manifest = json.loads((tree / 'SOURCE_MANIFEST.json').read_text(encoding='utf-8'))
    originals = [f for f in manifest['files'] if f['path'].split('/')[0] in PACKAGES]
    expected = {f['path']: f['sha256'] for f in originals}
    # Later entries supersede earlier ones for the same file.
    expected.update({m['path']: m['sha256'] for m in manifest['local_modifications']
                     if m['path'].split('/')[0] in PACKAGES})
    missing = [p for p in PACKAGES if not (vendor / p).is_dir()]
    if missing:
        raise SystemExit(f'找不到轮趣原厂源码：{vendor}（缺 {"、".join(missing)}）。\n'
                         f'仓库不分发这部分代码。请把原厂包 {ARCHIVE} 放到仓库根目录，'
                         '或用 WHEELTEC_SRC 指向包含这两个目录的路径。')
    for item in originals:
        path = vendor / item['path']
        if not path.is_file() or digest(path) != item['sha256']:
            raise SystemExit(f'原厂文件缺失或版本不符：{path}。补丁只适用于 {ARCHIVE}。')
    dest.mkdir(parents=True, exist_ok=True)
    for package in ('serial', *PACKAGES):
        shutil.rmtree(dest / package, ignore_errors=True)
    shutil.copytree(tree / 'serial', dest / 'serial', ignore=shutil.ignore_patterns('COLCON_IGNORE'))
    for item in originals:
        target = dest / item['path']
        target.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(vendor / item['path'], target)
    subprocess.run(['patch', '-p1', '--batch', '-i', str(root / 'deploy/patches/wheeltec_robot.patch')],
                   cwd=dest, check=True)
    for path, sha in expected.items():
        if digest(dest / path) != sha:
            raise SystemExit(f'打补丁后的文件与清单不符：{path}')
    return len(originals)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dest', type=Path, help='colcon source directory to (re)create packages in')
    parser.add_argument('--vendor', type=Path,
                        default=Path(os.environ.get('WHEELTEC_SRC') or ROOT / ARCHIVE))
    args = parser.parse_args()
    count = prepare(args.dest.resolve(), args.vendor.resolve())
    print(f'底盘源码已就绪：{count} 个原厂文件校验通过并已打补丁 → {args.dest}')


if __name__ == '__main__':
    sys.exit(main())
