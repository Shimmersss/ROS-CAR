import math
import unittest
import numpy as np
from navigation_bringup.mid360_core import (DeviceClock, MountConfig, OdomAnchor, VoxelMap, cloud_xyz, grid_files,
                                            invert, make_transform, matrix_to_quat, matrix_to_rpy,
                                            pack_pcd_header_check, pcd_bytes, quat_to_matrix,
                                            rpy_to_matrix, scan_ranges, stamp_from_seconds, xyz_payload)


def mount(**kw):
    cfg = dict(confirmed=True, xyz=[0.1, 0.0, 0.3], rpy=[0.0, 0.0, 0.0])
    cfg.update(kw)
    return MountConfig(cfg)


def imu_pose(m, x, y, yaw, world_offset=None):
    """World pose of the IMU when base_footprint sits at (x, y, yaw) in some world frame."""
    world_base = make_transform((x, y, 0.), rpy_to_matrix(0, 0, yaw))
    if world_offset is not None:
        world_base = world_offset @ world_base
    return world_base @ m.base_imu


class Transforms(unittest.TestCase):
    def test_quaternion_roundtrip(self):
        for rpy in [(0, 0, 0), (.1, -.2, 2.5), (0, 0, -3.1), (.5, .4, 1.)]:
            r = rpy_to_matrix(*rpy)
            self.assertTrue(np.allclose(quat_to_matrix(*matrix_to_quat(r)), r))
            self.assertTrue(np.allclose(matrix_to_rpy(r), rpy))

    def test_invalid_quaternion(self):
        with self.assertRaises(ValueError):
            quat_to_matrix(0, 0, 0, 0)
        with self.assertRaises(ValueError):
            quat_to_matrix(float('nan'), 0, 0, 1)

    def test_mount_requires_confirmation(self):
        with self.assertRaises(ValueError):
            MountConfig(dict(confirmed=False, xyz=[0, 0, .3], rpy=[0, 0, 0]))
        with self.assertRaises(ValueError):
            MountConfig(dict(confirmed=True, xyz=[0, 0], rpy=[0, 0, 0]))
        with self.assertRaises(ValueError):
            MountConfig(dict(confirmed=True, xyz=[0, 0, float('inf')], rpy=[0, 0, 0]))

    def test_scan_frame_is_level_below_lidar(self):
        m = mount(rpy=[0, .2, .3])
        self.assertTrue(np.allclose(m.base_scan[:3, 3], [.1, 0, 0]))
        self.assertTrue(np.allclose(m.base_scan[:3, :3], np.eye(3)))
        # LiDAR origin is straight above the scan frame origin at mount height.
        self.assertTrue(np.allclose(m.scan_lidar[:3, 3], [0, 0, .3]))


class Clock(unittest.TestCase):
    def test_offset_from_minimum_latency(self):
        c = DeviceClock(settle_samples=5)
        for i in range(10):
            c.update(100.+i*.005, 5000.+i*.005+(.002 if i % 2 else .010))
        self.assertTrue(c.valid())
        self.assertAlmostEqual(c.to_host(101.), 5001.002, places=6)

    def test_jump_resets(self):
        c = DeviceClock(settle_samples=3)
        for i in range(5):
            c.update(10.+i*.01, 1000.+i*.01)
        self.assertTrue(c.valid())
        c.update(500., 1000.06)  # device clock jumped forward
        self.assertFalse(c.valid())
        self.assertIsNone(c.to_host(500.))

    def test_invalid_stamp(self):
        c = DeviceClock(settle_samples=1)
        self.assertFalse(c.update(0., 1.))
        self.assertFalse(c.update(float('nan'), 1.))


class Anchor(unittest.TestCase):
    def test_odom_starts_at_identity_and_tracks_planar_pose(self):
        m = mount(rpy=[0, .05, 0])
        # Arbitrary gravity-aligned world: yaw 1 rad, offset origin.
        world = make_transform((3, -2, .4), rpy_to_matrix(0, 0, 1.))
        a = OdomAnchor(m)
        self.assertTrue(np.allclose(a.update(1., imu_pose(m, 0, 0, 0, world)), (0, 0, 0)))
        x, y, yaw = a.update(2., imu_pose(m, .3, .1, .2, world))
        self.assertAlmostEqual(x, .3)
        self.assertAlmostEqual(y, .1)
        self.assertAlmostEqual(yaw, .2)

    def test_world_points_map_to_odom(self):
        m = mount()
        world = make_transform((1, 1, 0), rpy_to_matrix(0, 0, -.5))
        a = OdomAnchor(m)
        self.assertIsNone(a.odom_points([[0, 0, 0]]))
        a.update(1., imu_pose(m, 0, 0, 0, world))
        point_in_odom = np.array([[2., 1., .5]])
        world_point = (world @ np.append(point_in_odom[0], 1))[:3]
        self.assertTrue(np.allclose(a.odom_points([world_point]), point_in_odom))

    def test_nonplanar_and_jump_latch(self):
        m = mount()
        a = OdomAnchor(m)
        a.update(1., imu_pose(m, 0, 0, 0))
        lifted = make_transform((0, 0, .5), np.eye(3)) @ imu_pose(m, 0, 0, 0)
        self.assertIsNone(a.update(1.1, lifted))
        self.assertEqual(a.fault, 'lio_nonplanar_pose')
        self.assertIsNone(a.update(1.2, imu_pose(m, 0, 0, 0)))
        self.assertAlmostEqual(a.fault_pose['z_m'], .5)
        self.assertAlmostEqual(a.fault_pose['stamp_s'], 1.1)
        self.assertAlmostEqual(a.fault_pose['max_tilt_deg'], 6.)
        b = OdomAnchor(m)
        b.update(1., imu_pose(m, 0, 0, 0))
        self.assertIsNone(b.update(1.1, imu_pose(m, 1., 0, 0)))  # 10 m/s
        self.assertEqual(b.fault, 'lio_pose_jump')

    def test_jitter_at_high_rate_is_not_a_jump(self):
        m = mount()
        a = OdomAnchor(m)
        for i in range(200):
            self.assertIsNotNone(a.update(1.+i*.001, imu_pose(m, .003*(i % 2), 0, .002*(i % 3))))
        self.assertEqual(a.fault, '')

    def test_disabled_jump_check_still_rejects_nonplanar_pose(self):
        m = mount()
        a = OdomAnchor(m, check_pose_jump=False)
        a.update(1., imu_pose(m, 0, 0, 0))
        self.assertTrue(np.allclose(a.update(1.1, imu_pose(m, 1., 0, 0)), (1., 0., 0.)))
        self.assertIsNone(a.update(1.05, imu_pose(m, 0, 0, 0)))
        lifted = make_transform((0, 0, .5), np.eye(3)) @ imu_pose(m, 0, 0, 0)
        self.assertIsNone(a.update(1.2, lifted))
        self.assertEqual(a.fault, 'lio_nonplanar_pose')

    def test_reordered_sample_ignored(self):
        m = mount()
        a = OdomAnchor(m)
        a.update(2., imu_pose(m, 0, 0, 0))
        self.assertIsNone(a.update(1.5, imu_pose(m, 5, 0, 0)))
        self.assertEqual(a.fault, '')


class Scan(unittest.TestCase):
    def setUp(self):
        self.m = mount(xyz=[0.1, 0.0, 0.3])
        self.args = dict(angle_increment=math.radians(1), range_min=.1, range_max=8.,
                         min_height=.05, max_height=1.2, body_box=(.5, .4))

    def lidar(self, base_points):
        return [(invert(self.m.base_lidar) @ np.append(p, 1))[:3] for p in base_points]

    def test_obstacle_bin_and_empty_inf(self):
        amin, amax, ranges = scan_ranges(self.lidar([(2.1, 0, .5)]), self.m, **self.args)
        self.assertAlmostEqual(amin, -math.pi)
        self.assertEqual(len(ranges), 360)
        self.assertAlmostEqual(amax-amin, 359*math.radians(1))
        self.assertAlmostEqual(np.nanmin(ranges), 2.0)
        self.assertEqual(int(np.argmin(ranges)), 180)
        self.assertEqual(int(np.isfinite(ranges).sum()), 1)

    def test_floor_ceiling_body_and_range_filtered(self):
        pts = [(2, 0, .01), (2, 1, 2.), (.2, .1, .5), (9.5, 0, .5), (float('nan'), 0, 0)]
        _, _, ranges = scan_ranges(self.lidar(pts), self.m, **self.args)
        self.assertTrue(np.isinf(ranges).all())

    def test_nearest_point_wins(self):
        _, _, ranges = scan_ranges(self.lidar([(3.1, 0, .5), (1.6, 0, .3)]), self.m, **self.args)
        self.assertAlmostEqual(float(ranges.min()), 1.5)

    def test_invalid_parameters(self):
        args = dict(self.args, angle_increment=0)
        with self.assertRaises(ValueError):
            scan_ranges([], self.m, **args)


class MapCloud(unittest.TestCase):
    def test_voxel_mean_and_pcd(self):
        v = VoxelMap(leaf_m=1.)
        self.assertEqual(v.add([[.1, .1, .1], [.3, .3, .3], [1.5, 0, 0], [float('nan'), 0, 0]]), 2)
        self.assertEqual(v.add([[.5, .5, .5]]), 0)
        pts = np.array(sorted(map(tuple, v.points())))
        self.assertTrue(np.allclose(pts, [(.3, .3, .3), (1.5, 0, 0)], atol=1e-6))
        self.assertEqual(pack_pcd_header_check(pcd_bytes(v.points())), 2)

    def test_voxel_cap(self):
        v = VoxelMap(leaf_m=1., max_voxels=1)
        v.add([[0, 0, 0], [5, 5, 5]])
        self.assertEqual(len(v), 1)


class GridFiles(unittest.TestCase):
    def test_trinary_pgm_is_flipped_and_matches_map_saver(self):
        # Row 0 is the bottom of the grid, the last row of the image.
        pgm, yaml = grid_files(3, 2, .05, (-14.1, -5.8, 0.), [0, 100, -1, 25, 65, 50], 'room.pgm')
        self.assertEqual(pgm, b'P5\n3 2\n255\n'+bytes([254, 0, 205, 254, 0, 205]))
        self.assertEqual(yaml.decode(), 'image: room.pgm\nmode: trinary\nresolution: 0.05\n'
                         'origin: [-14.1, -5.8, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
        rows, _ = grid_files(1, 2, .05, (0., 0., 0.), [0, 100], 'a.pgm')
        self.assertEqual(rows[-2:], bytes([0, 254]))

    def test_size_mismatch_rejected(self):
        with self.assertRaises(ValueError):
            grid_files(3, 2, .05, (0., 0., 0.), [0], 'a.pgm')


class Cloud(unittest.TestCase):
    def test_decode_padded_cloud(self):
        dtype = np.dtype({'names': ['x', 'y', 'z', 'i'], 'formats': ['<f4']*4,
                          'offsets': [0, 4, 8, 16], 'itemsize': 32})
        arr = np.zeros(2, dtype=dtype)
        arr['x'], arr['y'], arr['z'] = [1, 4], [2, 5], [3, 6]
        out = cloud_xyz([('x', 0, 7), ('y', 4, 7), ('z', 8, 7), ('i', 16, 7)], 32, arr.tobytes())
        self.assertTrue(np.allclose(out, [[1, 2, 3], [4, 5, 6]]))
        self.assertTrue(np.allclose(cloud_xyz([('x', 0, 7), ('y', 4, 7), ('z', 8, 7)], 12,
                                              xyz_payload(out)), out))
        with self.assertRaises(ValueError):
            cloud_xyz([('x', 0, 7)], 12, b'')

    def test_stamp(self):
        self.assertEqual(stamp_from_seconds(12.5), (12, 500000000))
        self.assertEqual(stamp_from_seconds(1.9999999999), (2, 0))


if __name__ == '__main__':
    unittest.main()


class CdrCloud(unittest.TestCase):
    def test_roundtrip(self):
        from navigation_bringup.mid360_core import parse_pointcloud2_cdr, pointcloud2_xyz_cdr
        pts = np.array([[1, 2, 3], [-4.5, 5, 6.25]], dtype=np.float32)
        for frame in ('odom', 'mid360', 'abc'):  # exercises string padding
            stamp, got_frame, xyz, end = parse_pointcloud2_cdr(pointcloud2_xyz_cdr(12.25, frame, pts))
            self.assertIsNone(end)
            self.assertAlmostEqual(stamp, 12.25)
            self.assertEqual(got_frame, frame)
            self.assertTrue(np.allclose(xyz, pts))

    def test_frame_end_from_point_times(self):
        from navigation_bringup.mid360_core import parse_pointcloud2_cdr, pointcloud2_xyz_cdr
        blob = pointcloud2_xyz_cdr(1., 'mid360', np.ones((2, 3)))
        with self.assertRaises(ValueError):  # no float64 timestamp field
            parse_pointcloud2_cdr(blob, 'timestamp')

    def test_truncated(self):
        from navigation_bringup.mid360_core import parse_pointcloud2_cdr, pointcloud2_xyz_cdr
        blob = pointcloud2_xyz_cdr(1., 'odom', np.ones((4, 3)))
        with self.assertRaises(ValueError):
            parse_pointcloud2_cdr(blob[:-20])
