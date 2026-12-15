"""MID360 navigation math without ROS imports: frames, device clock, scan, voxel map.

Frames used by the MID360 chain (all right-handed, metres):
  base_footprint  vehicle frame on the floor (x forward, z up)
  mid360          LiDAR point-cloud frame; static mount base_footprint->mid360 (measured)
  mid360_imu      built-in IMU; fixed offset inside the sensor (Point-LIO body frame)
  mid360_scan     level frame on the floor below the LiDAR origin; LaserScan frame
  lio_world       Point-LIO "camera_init" (gravity aligned, arbitrary origin/yaw)
  odom            base_footprint pose when Point-LIO odometry was first accepted
"""
from collections import deque
import math
import numpy as np

# Point-LIO MID360 extrinsic (LiDAR origin in IMU frame) is [-0.011, -0.02329, 0.04412],
# identity rotation; the IMU origin in the LiDAR frame is its negation.
MID360_IMU_IN_LIDAR = (0.011, 0.02329, -0.04412)


def _finite(values):
    return all(math.isfinite(float(v)) for v in values)


def quat_to_matrix(x, y, z, w):
    norm = math.sqrt(x*x+y*y+z*z+w*w)
    if not _finite((x, y, z, w)) or abs(norm-1) > 1e-3:
        raise ValueError('Quaternion must be finite and unit length')
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def rpy_to_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch),
                              math.sin(pitch), math.cos(yaw), math.sin(yaw))
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def matrix_to_rpy(rotation):
    r = np.asarray(rotation)
    pitch = math.asin(max(-1., min(1., -r[2, 0])))
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def matrix_to_quat(rotation):
    r = np.asarray(rotation)
    trace = r[0, 0]+r[1, 1]+r[2, 2]
    if trace > 0:
        s = 2*math.sqrt(trace+1)
        q = ((r[2, 1]-r[1, 2])/s, (r[0, 2]-r[2, 0])/s, (r[1, 0]-r[0, 1])/s, s/4)
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = 2*math.sqrt(1+r[0, 0]-r[1, 1]-r[2, 2])
        q = (s/4, (r[0, 1]+r[1, 0])/s, (r[0, 2]+r[2, 0])/s, (r[2, 1]-r[1, 2])/s)
    elif r[1, 1] > r[2, 2]:
        s = 2*math.sqrt(1+r[1, 1]-r[0, 0]-r[2, 2])
        q = ((r[0, 1]+r[1, 0])/s, s/4, (r[1, 2]+r[2, 1])/s, (r[0, 2]-r[2, 0])/s)
    else:
        s = 2*math.sqrt(1+r[2, 2]-r[0, 0]-r[1, 1])
        q = ((r[0, 2]+r[2, 0])/s, (r[1, 2]+r[2, 1])/s, s/4, (r[1, 0]-r[0, 1])/s)
    return q if q[3] >= 0 else tuple(-v for v in q)


def make_transform(translation, rotation):
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


def pose_to_transform(position, quaternion_xyzw):
    if not _finite(position):
        raise ValueError('Position must be finite')
    return make_transform(position, quat_to_matrix(*quaternion_xyzw))


def invert(transform):
    r = transform[:3, :3]
    return make_transform(-r.T @ transform[:3, 3], r.T)


def transform_points(transform, points):
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return points @ transform[:3, :3].T + transform[:3, 3]


class MountConfig:
    """Validated MID360 mount. Unconfirmed mounts are rejected, never defaulted."""

    def __init__(self, cfg):
        if cfg.get('confirmed') is not True:
            raise ValueError('MID360 mount is not confirmed; measure base_footprint->mid360 first')
        xyz, rpy = cfg.get('xyz'), cfg.get('rpy')
        imu = cfg.get('imu_in_lidar', list(MID360_IMU_IN_LIDAR))
        if (not isinstance(xyz, list) or not isinstance(rpy, list) or len(xyz) != 3 or len(rpy) != 3
                or len(imu) != 3 or not _finite(xyz+rpy+list(imu))):
            raise ValueError('Mount needs finite xyz[3], rpy[3] and imu_in_lidar[3]')
        if any(abs(v) > 2 for v in xyz):
            raise ValueError('Mount translation outside the vehicle envelope')
        self.xyz = [float(v) for v in xyz]
        self.rpy = [float(v) for v in rpy]
        self.base_lidar = make_transform(self.xyz, rpy_to_matrix(*self.rpy))
        self.base_imu = self.base_lidar @ make_transform(imu, np.eye(3))
        # Level scan frame on the floor directly below the LiDAR origin.
        self.base_scan = make_transform((self.xyz[0], self.xyz[1], 0.), np.eye(3))
        self.scan_lidar = invert(self.base_scan) @ self.base_lidar


class DeviceClock:
    """Map MID360 device stamps to host ROS time.

    Without PTP the sensor counts from power-on. offset = min(receive - stamp) over a
    window bounds the transport latency from below; samples far above that minimum or
    any jump of the minimum mark a clock discontinuity and invalidate the mapping.
    """

    def __init__(self, window_s=5., max_latency_s=.25, settle_samples=20):
        if not 0 < max_latency_s < window_s:
            raise ValueError('Invalid clock window')
        self.window_s, self.max_latency_s, self.settle = window_s, max_latency_s, settle_samples
        self.samples = deque()
        self.count = 0

    def reset(self):
        self.samples.clear()
        self.count = 0

    def update(self, device_s, receive_s):
        if not _finite((device_s, receive_s)) or device_s <= 0:
            self.reset()
            return False
        delta = receive_s-device_s
        if self.samples:
            low = min(d for _, d in self.samples)
            # Device clock jumped (reboot, PTP lock) or the stream stalled heavily.
            if delta < low-self.max_latency_s or delta > low+self.max_latency_s:
                self.reset()
        self.samples.append((receive_s, delta))
        while self.samples and receive_s-self.samples[0][0] > self.window_s:
            self.samples.popleft()
        self.count += 1
        return self.valid()

    def valid(self):
        return self.count >= self.settle and bool(self.samples)

    def to_host(self, device_s):
        if not self.valid() or not math.isfinite(device_s):
            return None
        return device_s+min(d for _, d in self.samples)


class OdomAnchor:
    """Turn Point-LIO IMU poses in lio_world into planar odom->base_footprint.

    odom is base_footprint at the first accepted sample. Large height/tilt or speed
    inconsistencies latch a fault: the bridge stops publishing so consumers time out.
    """

    def __init__(self, mount, max_height_m=.15, max_tilt_rad=math.radians(6.),
                 max_speed_mps=1.5, max_yaw_rate_rps=3., *, check_pose_jump=True):
        self.mount = mount
        self.limits = (max_height_m, max_tilt_rad, max_speed_mps, max_yaw_rate_rps)
        self.check_pose_jump = check_pose_jump
        self.odom_world = None
        self.last = None
        self.reference = None
        self.min_dt = .05
        self.fault = ''
        self.fault_pose = None

    def update(self, stamp_s, world_imu):
        if self.fault:
            return None
        if self.last is not None and stamp_s <= self.last[0]:
            return None  # duplicated or reordered sample: ignore, keep last good output
        world_base = world_imu @ invert(self.mount.base_imu)
        if self.odom_world is None:
            self.odom_world = invert(world_base)
        odom_base = self.odom_world @ world_base
        roll, pitch, yaw = matrix_to_rpy(odom_base[:3, :3])
        x, y, z = odom_base[:3, 3]
        max_h, max_tilt, max_v, max_w = self.limits
        if abs(z) > max_h or abs(roll) > max_tilt or abs(pitch) > max_tilt:
            self.fault_pose = dict(stamp_s=float(stamp_s), z_m=float(z),
                                   roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch),
                                   max_height_m=max_h, max_tilt_deg=math.degrees(max_tilt))
            self.fault = 'lio_nonplanar_pose'
            return None
        # Compare against a reference at least min_dt old: millimetre jitter between
        # closely spaced samples must not look like a jump.
        ref = self.reference
        if self.check_pose_jump and ref is not None and stamp_s-ref[0] >= self.min_dt:
            dt = stamp_s-ref[0]
            dyaw = math.atan2(math.sin(yaw-ref[3]), math.cos(yaw-ref[3]))
            if math.hypot(x-ref[1], y-ref[2]) > max_v*dt+.02 or abs(dyaw) > max_w*dt+.02:
                self.fault = 'lio_pose_jump'
                return None
        if ref is None or stamp_s-ref[0] >= self.min_dt:
            self.reference = (stamp_s, x, y, yaw)
        self.last = (stamp_s, x, y, yaw)
        return x, y, yaw

    def odom_points(self, world_points):
        if self.odom_world is None or self.fault:
            return None
        return transform_points(self.odom_world, world_points)


def scan_ranges(points_lidar, mount, angle_increment, range_min, range_max,
                min_height, max_height, body_box, body_padding=.03):
    """Project MID360 points to a LaserScan in mid360_scan. Empty bins are +inf.

    body_box=(length, width) of the vehicle centred on base_footprint; points inside
    it (plus padding) are self-hits and removed. Heights are above the floor plane.
    """
    if (not _finite((angle_increment, range_min, range_max, min_height, max_height)) or angle_increment <= 0
            or not 0 <= range_min < range_max or min_height >= max_height):
        raise ValueError('Invalid scan parameters')
    bins = int(round(2*math.pi/angle_increment))
    ranges = np.full(bins, np.inf)
    pts = np.asarray(points_lidar, dtype=np.float64).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    if len(pts):
        scan = transform_points(mount.scan_lidar, pts)
        base = scan+mount.base_scan[:3, 3]
        half_l, half_w = body_box[0]/2+body_padding, body_box[1]/2+body_padding
        inside = (np.abs(base[:, 0]) <= half_l) & (np.abs(base[:, 1]) <= half_w)
        keep = (~inside) & (scan[:, 2] >= min_height) & (scan[:, 2] <= max_height)
        scan = scan[keep]
        dist = np.hypot(scan[:, 0], scan[:, 1])
        ok = (dist >= range_min) & (dist <= range_max)
        scan, dist = scan[ok], dist[ok]
        idx = np.floor((np.arctan2(scan[:, 1], scan[:, 0])+math.pi)/angle_increment).astype(np.int64) % bins
        np.minimum.at(ranges, idx, dist)
    return -math.pi, -math.pi+(bins-1)*angle_increment, ranges


class VoxelMap:
    """Bounded map cloud: one running-mean point per voxel."""

    def __init__(self, leaf_m=.1, max_voxels=3_000_000):
        if not math.isfinite(leaf_m) or leaf_m <= 0:
            raise ValueError('leaf_m must be positive')
        self.leaf, self.max_voxels = leaf_m, max_voxels
        self.voxels = {}

    def __len__(self):
        return len(self.voxels)

    def add(self, points):
        pts = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if not len(pts):
            return 0
        keys = np.floor(pts/self.leaf).astype(np.int64)
        uniq, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
        sums = np.zeros((len(uniq), 3))
        np.add.at(sums, inverse.reshape(-1), pts)
        added = 0
        for key, s, n in zip(map(tuple, uniq), sums, counts):
            old = self.voxels.get(key)
            if old is None:
                if len(self.voxels) >= self.max_voxels:
                    continue
                self.voxels[key] = [s, int(n)]
                added += 1
            else:
                old[0] = old[0]+s
                old[1] += int(n)
        return added

    def points(self):
        if not self.voxels:
            return np.zeros((0, 3), dtype=np.float32)
        return np.array([s/n for s, n in self.voxels.values()], dtype=np.float32)


def pcd_bytes(points):
    pts = np.asarray(points, dtype='<f4').reshape(-1, 3)
    header = ('# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\n'
              'TYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\n'
              'DATA binary\n' % (len(pts), len(pts)))
    return header.encode('ascii')+pts.tobytes()


def grid_files(width, height, resolution, origin, data, image):
    """(pgm, yaml) bytes of an occupancy grid, as nav2 map_saver's trinary mode.

    free_thresh is 0.196, not map_saver's 0.25: map_server reads the unknown gray 205 as
    (255-205)/255 = 0.19608, which 0.25 would turn into free space.
    """
    grid = np.asarray(data, dtype=np.int8).reshape(height, width)
    pixels = np.full(grid.shape, 205, np.uint8)
    pixels[(grid >= 0) & (grid <= 25)] = 254
    pixels[grid >= 65] = 0
    yaml = ('image: %s\nmode: trinary\nresolution: %.6g\norigin: [%.6g, %.6g, %.6g]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % ((image, resolution)+tuple(origin)))
    pgm = b'P5\n%d %d\n255\n' % (width, height)+pixels[::-1].tobytes()
    return pgm, yaml.encode('utf-8')


_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def cloud_xyz(fields, point_step, data, is_bigendian=False):
    """Decode x,y,z of a PointCloud2 payload. fields: iterable of (name, offset, datatype)."""
    spec = {name: (offset, datatype) for name, offset, datatype in fields}
    if not all(k in spec for k in 'xyz') or point_step <= 0:
        raise ValueError('PointCloud2 needs x, y, z fields')
    order = '>' if is_bigendian else '<'
    names, formats, offsets = [], [], []
    for k in 'xyz':
        offset, datatype = spec[k]
        if datatype not in (7, 8):
            raise ValueError('x, y, z must be float fields')
        names.append(k)
        formats.append(order+_DTYPES[datatype])
        offsets.append(offset)
    dtype = np.dtype({'names': names, 'formats': formats, 'offsets': offsets, 'itemsize': point_step})
    count = len(data)//point_step
    arr = np.frombuffer(bytes(data[:count*point_step]), dtype=dtype, count=count)
    return np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float64)


def xyz_payload(points):
    """Little-endian float32 x,y,z payload (point_step 12) for PointCloud2."""
    return np.asarray(points, dtype='<f4').reshape(-1, 3).tobytes()


def stamp_from_seconds(seconds):
    sec = math.floor(seconds)
    nsec = int(round((seconds-sec)*1e9))
    if nsec >= 1_000_000_000:
        sec, nsec = sec+1, nsec-1_000_000_000
    return int(sec), nsec


def pack_pcd_header_check(blob):
    """Return the point count stated by a binary PCD written by pcd_bytes (tests/tools)."""
    head, _, body = blob.partition(b'DATA binary\n')
    for line in head.decode('ascii').splitlines():
        if line.startswith('POINTS '):
            n = int(line.split()[1])
            if len(body) != 12*n:
                raise ValueError('PCD size mismatch')
            return n
    raise ValueError('PCD POINTS missing')


class _Cdr:
    """Little/big-endian CDR reader; alignment is relative to the payload after the 4-byte header."""

    def __init__(self, raw):
        self.buf = memoryview(raw)
        if len(self.buf) < 4 or self.buf[0] != 0 or self.buf[1] not in (0, 1):
            raise ValueError('Not a plain CDR payload')
        self.order = '<' if self.buf[1] == 1 else '>'
        self.pos = 4

    def _align(self, n):
        self.pos += (-(self.pos-4)) % n

    def _take(self, n):
        if self.pos+n > len(self.buf):
            raise ValueError('Truncated CDR payload')
        out = self.buf[self.pos:self.pos+n]
        self.pos += n
        return out

    def u8(self):
        return self._take(1)[0]

    def u32(self):
        self._align(4)
        return int.from_bytes(self._take(4), 'little' if self.order == '<' else 'big')

    def i32(self):
        v = self.u32()
        return v-(1 << 32) if v >= 1 << 31 else v

    def string(self):
        n = self.u32()
        raw = bytes(self._take(n))
        return raw[:-1].decode() if n else ''


def parse_pointcloud2_cdr(raw, time_field=None, time_scale=1e-9, want_xyz=True):
    """(header stamp, frame, x/y/z or None, max(time_field)*time_scale or None) of a serialized
    sensor_msgs/PointCloud2, without building rclpy objects.

    Livox PointCloud2 carries an absolute per-point device time in ns ("timestamp", float64),
    so its maximum is the device time of the frame end.
    """
    r = _Cdr(raw)
    sec, nsec = r.i32(), r.u32()
    frame = r.string()
    height, width = r.u32(), r.u32()
    fields = []
    for _ in range(r.u32()):
        name = r.string()
        offset = r.u32()
        datatype = r.u8()
        r.u32()  # count
        fields.append((name, offset, datatype))
    big = bool(r.u8())
    point_step = r.u32()
    r.u32()  # row_step
    size = r.u32()
    data = r._take(size)
    if point_step and size < height*width*point_step:
        raise ValueError('PointCloud2 data shorter than height*width*point_step')
    end = None
    if time_field is not None:
        spec = {name: (offset, datatype) for name, offset, datatype in fields}
        if time_field not in spec or spec[time_field][1] != 8 or not point_step:
            raise ValueError('PointCloud2 lacks float64 field '+time_field)
        count = len(data)//point_step
        if count:
            col = np.frombuffer(bytes(data[:count*point_step]), dtype=np.dtype({
                'names': ['t'], 'formats': [('>' if big else '<')+'f8'], 'offsets': [spec[time_field][0]],
                'itemsize': point_step}), count=count)['t']
            col = col[np.isfinite(col)]
            end = float(col.max())*time_scale if len(col) else None
    xyz = cloud_xyz(fields, point_step, data, big) if want_xyz else None
    return sec+nsec*1e-9, frame, xyz, end


def pointcloud2_xyz_cdr(stamp_s, frame_id, points):
    """Serialize an x/y/z float32 sensor_msgs/PointCloud2 (little-endian CDR)."""
    pts = np.asarray(points, dtype='<f4').reshape(-1, 3)
    out = bytearray(b'\x00\x01\x00\x00')

    def align(n):
        out.extend(b'\x00'*((-(len(out)-4)) % n))

    def u32(v):
        align(4)
        out.extend(int(v).to_bytes(4, 'little'))

    def string(s):
        raw = s.encode()+b'\x00'
        u32(len(raw))
        out.extend(raw)
    sec, nsec = stamp_from_seconds(stamp_s)
    u32(sec & 0xffffffff)
    u32(nsec)
    string(frame_id)
    u32(1)
    u32(len(pts))
    u32(3)
    for i, name in enumerate('xyz'):
        string(name)
        u32(4*i)
        out.append(7)  # FLOAT32
        u32(1)
    out.append(0)  # is_bigendian
    u32(12)
    u32(12*len(pts))
    u32(12*len(pts))
    out.extend(pts.tobytes())
    out.append(1)  # is_dense
    return bytes(out)
