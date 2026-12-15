"""The ESTIMATED navigation profiles (user request 2026-12-03): they load, pass the guard's own
checks, crop the self returns seen on the car, and stay explicitly marked as estimates."""
import math
import sys
from pathlib import Path
import numpy as np
import yaml
from navigation_bringup.mid360_core import MountConfig, scan_ranges

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent/'motion_guard'))
from motion_guard.safety import SafetyConfig, directional_bounds, stopping_distance  # noqa: E402


def safety_params():
    return yaml.safe_load((ROOT/'config/safety_estimate.yaml').read_text())['/**']['ros__parameters']


def mid360():
    return yaml.safe_load((ROOT/'config/mid360_estimate.yaml').read_text())


def test_profiles_are_labelled_estimates():
    for name in ('safety_estimate.yaml', 'mid360_estimate.yaml'):
        assert 'ESTIMATE, NOT MEASURED' in (ROOT/'config'/name).read_text()
    # The measured-only defaults stay unconfirmed.
    assert mid360_default()['mount']['confirmed'] is False


def mid360_default():
    return yaml.safe_load((ROOT/'config/mid360.yaml').read_text())


def test_safety_estimate_satisfies_guard_config_and_stays_motion_off():
    p = safety_params()
    cfg = SafetyConfig(**{k: p[k] for k in SafetyConfig.__dataclass_fields__})
    assert p['motion_enabled'] is False
    assert p['geometry_confirmed'] and p['stopping_model_confirmed'] and p['mount_calibrated']
    assert cfg.allow_infinite_clear is True
    assert cfg.max_linear_mps <= .2 and cfg.max_angular_rps <= .5


def test_guard_blind_zone_and_body_crop_agree():
    p, m = safety_params(), mid360()
    mount = MountConfig(m['mount'])
    x, y = mount.xyz[:2]
    # Guard rule: the LiDAR range_min disk must lie inside the confirmed body box.
    assert abs(x)+m['scan']['range_min'] <= p['length_m']/2
    assert abs(y)+m['scan']['range_min'] <= p['width_m']/2
    # Whatever the scan crops as "vehicle" is the guard's body: never larger than it.
    assert m['scan']['body_length_m'] <= p['length_m'] and m['scan']['body_width_m'] <= p['width_m']


def test_crop_removes_observed_self_returns_but_keeps_outside_obstacles():
    m = mid360()
    mount = MountConfig(m['mount'])
    s = m['scan']
    z = .2-mount.xyz[2]  # 0.2 m above the floor, in the (level) LiDAR frame
    self_hit = [0., .234, z]         # nearest return seen on 2026-12-02 (left of the LiDAR)
    obstacle = [.6, 0., z]
    _, _, ranges = scan_ranges([self_hit, obstacle], mount, math.radians(s['angle_increment_deg']),
                               s['range_min'], s['range_max'], s['min_height_m'], s['max_height_m'],
                               (s['body_length_m'], s['body_width_m']), s['body_padding_m'])
    finite = ranges[np.isfinite(ranges)]
    assert len(finite) == 1 and abs(finite[0]-.6) < .01


def test_urdf_profile_gives_the_requested_gaps_and_headroom():
    p = yaml.safe_load((ROOT/'config/safety_urdf.yaml').read_text())['/**']['ros__parameters']
    assert 'ESTIMATE, NOT MEASURED' in (ROOT/'config/safety_urdf.yaml').read_text()
    assert p['motion_enabled'] is False
    cfg = SafetyConfig(**{k: p[k] for k in SafetyConfig.__dataclass_fields__})
    front, side, rear = .169, .095, .103  # mini_akm_robot.urdf meshes around base_link
    assert cfg.length_m/2 >= front and cfg.width_m/2 >= side
    assert cfg.max_linear_mps >= .119  # 0.10 Nav2 cruise plus wheel-odometry noise
    lo, hi, half = directional_bounds(cfg, 1, math.radians(1))
    assert stopping_distance(cfg.max_linear_mps, cfg) < hi-front < .25
    assert .10 < half-side < .20 and .10 < -lo-rear < .20
    # The blind disk of either known mount stays inside the body, as the guard requires.
    assert .0085+mid360()['scan']['range_min'] <= cfg.length_m/2
    assert mid360()['scan']['range_min'] <= cfg.width_m/2


def test_estimated_turn_radius_from_urdf_is_below_the_software_radius():
    # mini_akm_robot.urdf: front steering joints x=0.0736, rear axle x=-0.0697, limit 0.39 rad.
    wheelbase = .0736+.0697
    assert wheelbase/math.tan(.39) < .4  # the 0.4 m used by Smac, adapter and gamepad is wider
