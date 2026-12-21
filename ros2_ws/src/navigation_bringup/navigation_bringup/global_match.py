"""Stationary 3-D cloud to saved map search over all planar poses (no motion I/O)."""
import math
from pathlib import Path

import cv2
import numpy as np
import yaml


RETRYABLE = frozenset(('weak_global_match', 'ambiguous_global_match', 'insufficient_geometry'))


def first_clear_match(next_input, solve, attempts):
    """Return (input, result) for the first attempt with a clear match.

    next_input(i) must supply a completely fresh scan for attempt i; it may raise to stop.
    Only weak, ambiguous or thin-geometry rejections are retried. Any other error, and the
    last rejection, propagate unchanged. A rejected scan is never reused or combined."""
    for i in range(attempts):
        data = next_input(i)
        try:
            return data, solve(data)
        except ValueError as exc:
            if str(exc) not in RETRYABLE or i == attempts-1:
                raise


def load_map(yaml_path, pcd_path):
    """Read the binary XYZ layout written by the MID360 map recorder."""
    path = Path(yaml_path)
    config = yaml.safe_load(path.read_text())
    image = cv2.imread(str(path.parent / config['image']), cv2.IMREAD_GRAYSCALE)
    res = float(config['resolution'])
    origin = np.array(config['origin'], dtype=float)
    if (image is None or config.get('negate', 0) or origin.shape != (3,) or
            not np.isfinite(origin).all() or origin[2] != 0 or not .01 <= res <= .3):
        raise ValueError('unsupported_map_geometry')
    with open(pcd_path, 'rb') as f:
        fields = {}
        for _ in range(40):
            line = f.readline(512).decode('ascii').split()
            if line:
                fields[line[0]] = line[1:]
                if line[0] == 'DATA':
                    break
        if any(fields.get(k) != v.split() for k, v in (
                ('FIELDS', 'x y z'), ('SIZE', '4 4 4'), ('TYPE', 'F F F'),
                ('COUNT', '1 1 1'), ('DATA', 'binary'))):
            raise ValueError('unsupported_pcd')
        count = int(fields['POINTS'][0])
        if not 100 <= count <= 5000000:
            raise ValueError('invalid_map_size')
        points = np.fromfile(f, '<f4', count=count*3).reshape(-1, 3)
        if len(points) != count:
            raise ValueError('truncated_map')
    return points, image[::-1] > 255*(1.-float(config['free_thresh'])), origin[:2], res


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, s], [-s, c]])


def features(points):
    # Horizontal floor and ceiling planes do not constrain yaw or planar translation.
    p = points[np.isfinite(points).all(axis=1) & (points[:, 2] > .2) & (points[:, 2] < 2.45)]
    return p[:, :2], np.searchsorted([.85, 1.65], p[:, 2])


def limits(free, res):
    extent = np.array(free.shape[::-1])*res
    if max(extent) > 120 or np.prod(extent) > 2400:
        raise ValueError('map_too_large')
    return extent


def raster(xy, layer, origin, extent, cell, sigma):
    width, height = np.ceil(extent/cell).astype(int)+1
    image = np.zeros((height, width, 3), np.float32)
    x, y = np.rint((xy-origin)/cell).astype(int).T
    keep = (x >= 0) & (x < width) & (y >= 0) & (y < height)
    image[y[keep], x[keep], layer[keep]] = 1.
    for i in range(3):
        d = cv2.distanceTransform((image[:, :, i] == 0).astype('uint8'), cv2.DIST_L2, 5)
        image[:, :, i] = np.exp(-.5*(d*cell/sigma)**2)
    return image


def distinct(a, b):
    return math.hypot(a[1]-b[1], a[2]-b[2]) > .65 or abs(math.remainder(a[3]-b[3], 2*math.pi)) > .26


def match(world, scan):
    """Return map x, y, yaw of the scan origin and support; reject ambiguous solutions."""
    cv2.setNumThreads(1)
    points, free, origin, res = world
    extent = limits(free, res)
    xy, layer = features(points)
    q, bands = features(scan)
    use = (np.linalg.norm(q, axis=1) < 18.) & (np.linalg.norm(q, axis=1) > .4)
    q, bands = q[use], bands[use]
    _, idx = np.unique(np.column_stack((np.rint(q/.12), bands)), axis=0, return_index=True)
    q, bands = q[idx], bands[idx]
    if len(q) < 120 or np.linalg.eigvalsh(np.cov(q.T))[0] < .18:
        raise ValueError('insufficient_geometry')

    cell, pad = .16, 114
    dims = np.ceil(extent/cell).astype(int)
    x, y = np.minimum((np.arange(dims.max())*cell/res).astype(int)[None, :],
                      np.array(free.shape[::-1])[:, None]-1)
    valid = free[np.ix_(y[:dims[1]], x[:dims[0]])]
    coarse = raster(xy, layer, origin-pad*cell, extent+2*pad*cell, cell, .19)
    candidates = []
    for degree in range(-180, 180, 4):
        yaw = math.radians(degree)
        u, v = np.rint(q @ rotation(yaw)/cell).astype(int).T+pad
        template = np.zeros((2*pad+1, 2*pad+1, 3), np.float32)
        template[v, u, bands] = 1.
        scores = cv2.matchTemplate(coarse, template, cv2.TM_CCORR)[:dims[1], :dims[0]]
        scores /= template.sum()
        scores[~valid] = 0.
        for _ in range(3):
            _, score, _, (i, j) = cv2.minMaxLoc(scores)
            if score < .25:
                break
            candidates.append((score, *(origin+cell*np.array([i, j])), yaw))
            cv2.circle(scores, (i, j), 4, 0., -1)

    fine = raster(xy, layer, origin, extent, .05, .075)
    trials = []
    for candidate in sorted(candidates, reverse=True):
        if any(not distinct(candidate, t) for t in trials):
            continue
        trials.append(candidate)
        if len(trials) >= 12:
            break
    refined = []
    offsets = np.array([(i, j) for i in range(-2, 3) for j in range(-2, 3)])
    for trial in trials:
        best = (-1., *trial[1:])
        for step, angle in ((.1, 1.5), (.05, .5)):
            _, x, y, yaw = best
            centers = (np.array([x, y])-origin) + offsets*step
            gx, gy = np.floor(centers/res).astype(int).T
            inside = (gx >= 0) & (gy >= 0) & (gx < free.shape[1]) & (gy < free.shape[0])
            centers = centers[inside][free[gy[inside], gx[inside]]]
            if not len(centers):
                break
            for a in yaw+np.radians(np.arange(-2, 3)*angle):
                i, j = np.rint(((q @ rotation(a))[:, None]+centers)/.05).astype(int).transpose(2, 0, 1)
                ok = (i >= 0) & (j >= 0) & (i < fine.shape[1]) & (j < fine.shape[0])
                scores = (fine[np.where(ok, j, 0), np.where(ok, i, 0), bands[:, None]]*ok).mean(axis=0)
                k = scores.argmax()
                best = max(best, (float(scores[k]), *(centers[k]+origin), float(a)))
        refined.append(best)
    if not refined or max(refined)[0] < .55:
        raise ValueError('weak_global_match')
    best = max(refined)
    runner = max((t[0] for t in refined if distinct(t, best)), default=0.)
    if best[0]-runner < .08:
        raise ValueError('ambiguous_global_match')
    return (*best[1:], best[0], runner)
