"""Remembered pose file: only on the same, unchanged map."""
import json
import math
import os

from navigation_bringup import last_pose


def files(folder, name):
    grid, cloud = folder/(name+'.yaml'), folder/(name+'.pcd')
    grid.write_text('grid'); cloud.write_text('cloud')
    return str(grid), str(cloud)


def test_round_trip_and_map_identity(tmp_path):
    path, first, second = tmp_path/'state/last_pose.json', files(tmp_path, 'a'), files(tmp_path, 'b')
    key = last_pose.map_key(*first)
    assert last_pose.load(path, key) is None
    last_pose.save(path, key, (1.23456, -2., 3.))
    assert last_pose.load(path, key)[0] == (1.2346, -2., 3.)
    assert last_pose.load(path, last_pose.map_key(*second)) is None
    os.utime(first[1], ns=(1, 1))  # edited cloud under the same name
    assert last_pose.load(path, last_pose.map_key(*first)) is None
    assert [p.name for p in path.parent.iterdir()] == ['last_pose.json']
    last_pose.discard(path); last_pose.discard(path)
    assert last_pose.load(path, key) is None


def test_damaged_files_are_ignored(tmp_path):
    path = tmp_path/'last_pose.json'
    for text in ('', '[]', '{}', json.dumps(dict(map=1, pose=[1, 2], stamp_ns=1)),
                 '{"map": 1, "pose": [NaN, 0, 0], "stamp_ns": 1}'):
        path.write_text(text)
        assert last_pose.load(path, 1) is None


def test_small_jitter_does_not_rewrite():
    assert last_pose.moved(None, (0., 0., 0.))
    assert not last_pose.moved((0., 0., math.pi), (.02, .02, -math.pi+.01))
    assert last_pose.moved((0., 0., 0.), (.06, 0., 0.)) and last_pose.moved((0., 0., 0.), (0., 0., .05))


def test_console_choice_wins_over_the_environment(tmp_path, monkeypatch):
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('NAV_MAP', '/env/old.yaml'); monkeypatch.setenv('NAV_CLOUD_MAP', '/env/old.pcd')
    assert last_pose.current_map() == ('/env/old.yaml', '/env/old.pcd')
    choice = tmp_path/'.config/roscar/navigation-map.json'
    choice.parent.mkdir(parents=True)
    choice.write_text(json.dumps(dict(name='floor/new', digest='x')))
    assert last_pose.current_map() == tuple(str(tmp_path/'ROSCAR-maps/floor'/n) for n in ('new.yaml', 'new.pcd'))
