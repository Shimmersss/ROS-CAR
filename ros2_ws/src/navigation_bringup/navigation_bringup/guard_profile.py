"""Shared motion_guard parameters for integrated and separately owned navigation."""
from pathlib import Path

import yaml

from motion_guard.safety import SafetyConfig


def read_safety(path):
    safety = yaml.safe_load(Path(path).read_text())['/**']['ros__parameters']
    SafetyConfig(**{key: safety[key] for key in SafetyConfig.__dataclass_fields__})
    return safety


def guard_parameters(safety_path, follow, *, lidar, task, scan, motion_enabled, emergency_kws_required,
                     directional_clearance=False, resume_on_clear=False):
    params = {
        'base_frame': 'base_link' if task == 'goal' else 'base_footprint',
        'expected_source': follow['expected_source'],
        'target_frame': follow['target_frame'],
        'motion_enabled': motion_enabled,
        'emergency_kws_required': emergency_kws_required,
        'directional_clearance': directional_clearance,
        'resume_on_clear': resume_on_clear,
    }
    if lidar == 'mid360':
        params['scan_frame'] = 'mid360_scan'
    # Legacy N10P with auto leaves radar_required to the safety file.
    if scan != 'auto' or lidar == 'mid360':
        params['radar_required'] = scan != 'false'
    return [safety_path, params]
