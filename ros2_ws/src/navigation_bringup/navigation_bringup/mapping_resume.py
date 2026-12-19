"""Align a saved MID360 grid and cloud to the current mapping odom frame."""
from pathlib import Path
import re

import cv2
import numpy as np
import yaml

from .global_match import load_map, match, rotation


def checkpoint(root, name):
    if not re.fullmatch(r'[\w-]+(?:/[\w-]+)*', name):
        raise ValueError('invalid_map_name')
    base = Path(root).expanduser().resolve() / name
    meta, image, cloud = (base.with_suffix(ext) for ext in ('.yaml', '.pgm', '.pcd'))
    for path, limit in ((meta, 8192), (image, 16001024), (cloud, 60004096)):
        if path.resolve() != path or not path.is_file() or path.stat().st_size > limit:
            raise ValueError('invalid_map_bundle')
    config = yaml.safe_load(meta.read_text())
    if not isinstance(config, dict) or config.get('image') != image.name:
        raise ValueError('invalid_map_image')
    world = load_map(meta, cloud)
    if not np.isfinite(world[0]).all():
        raise ValueError('invalid_cloud')
    gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)[::-1]
    occupied = gray < 255*(1-float(config['occupied_thresh']))
    return world, np.where(occupied, 100, np.where(world[1], 0, -1)).astype(np.int8)


class Prior:
    """Keep the old data immutable. Only the displayed/saved union is resampled."""
    def __init__(self, world, cells, scan, center):
        points, _, origin, self.res = world
        relative = scan.copy()
        relative[:, :2] -= center
        x, y, yaw, self.score, _ = match(world, relative)
        # match estimates old <- (current odom translated to the current car).
        self.rot = rotation(yaw).T
        self.offset = np.asarray(center) - np.array([x, y]) @ self.rot
        self.points = points.copy()
        self.points[:, :2] = points[:, :2] @ self.rot + self.offset
        self.origin = origin @ self.rot + self.offset
        self.cells = cells
        # Inverse nearest-neighbour sampling can skip thin obstacles at oblique angles.
        occupied = np.argwhere(cells == 100)[:, ::-1]
        self.obstacles = (occupied + .5) @ self.rot

    def union(self, current, origin, res):
        if not np.isclose(res, self.res) or not np.isfinite(origin).all():
            raise ValueError('incompatible_grid')
        # Transform cell boundaries for bounds, then centres for interpolation.
        h, w = self.cells.shape
        corners = np.array([[0, 0], [w, 0], [0, h], [w, h]]) @ self.rot
        delta = (self.origin - origin) / res
        lo = np.minimum(0, np.floor((corners + delta).min(0))).astype(int)
        hi = np.maximum(current.shape[::-1], np.ceil((corners + delta).max(0))).astype(int)
        width, height = map(int, hi-lo)
        if not (0 < width < 32767 and 0 < height < 32767 and width*height <= 16000000):
            raise ValueError('merged_grid_too_large')
        shift = delta - lo + np.full(2, .5) @ self.rot - .5
        matrix = np.column_stack([self.rot.T, shift])
        out = cv2.warpAffine(self.cells, matrix, (width, height),
                             flags=cv2.INTER_NEAREST, borderValue=-1)
        x, y = np.floor(self.obstacles + delta - lo).astype(int).T
        out[y, x] = 100
        i, j = -lo
        region = out[j:j+current.shape[0], i:i+current.shape[1]]
        # Never erase a previously occupied cell with unknown or free space.
        np.maximum(region, current, out=region)
        return out, origin + lo*res
