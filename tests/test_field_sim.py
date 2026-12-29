import sys
from pathlib import Path
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts/field_sim'))
import scene  # noqa: E402


class FieldScene(unittest.TestCase):
    def test_heights_come_from_the_cloud(self):
        occupied = np.zeros((6, 8), bool)
        occupied[2, 1:7] = True
        cloud = np.array([(.075, .125, 1.1), (.325, .125, 9.), (.325, .125, -1.)], '<f4')
        levels = scene.wall_heights(occupied, cloud, (0., 0.), .05)
        self.assertAlmostEqual(levels[2, 1]*scene.STEP, 1.2)
        self.assertAlmostEqual(levels[2, 6]*scene.STEP, scene.UNSEEN)  # ceiling and below-floor points ignored
        self.assertEqual(levels[~occupied].sum(), 0)

    def test_boxes_cover_the_walls_exactly(self):
        levels = np.random.default_rng(1).integers(0, 3, (20, 30))
        seen = np.zeros_like(levels)
        for left, right, bottom, top, level in scene.rectangles(levels):
            self.assertTrue((levels[bottom:top, left:right] == level).all())
            seen[bottom:top, left:right] += 1
        np.testing.assert_array_equal(seen, levels > 0)

    def test_mesh_of_one_cell_is_a_box_without_floor(self):
        levels = np.zeros((3, 3), int)
        levels[1, 1] = 5
        text, faces = scene.wall_mesh(levels, (0., 0.), .05)
        self.assertEqual(faces, 5)
        self.assertIn('IndexedFaceSet', text)

    def test_cloud_format_is_checked(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'x.pcd'
            path.write_bytes(b'FIELDS x y z intensity\nSIZE 4 4 4 4\nDATA binary\n')
            with self.assertRaises(ValueError):
                scene.read_cloud(path)


def test_bundled_field_builds_without_old_workspace(tmp_path, monkeypatch):
    import hashlib
    import json
    import os

    monkeypatch.delenv('WHEELTEC_MESH_DIR', raising=False)
    manifest = scene.ROOT / 'simulation/maps/SHA256SUMS'
    for line in manifest.read_text().splitlines():
        checksum, name = line.split()
        assert hashlib.sha256((scene.ROOT / name).read_bytes()).hexdigest() == checksum
    assert scene.MAP.parent == manifest.parent / 'field'
    model = scene.prepare_vehicle.prepare(tmp_path / 'protos')
    out = tmp_path / 'field'
    (out / 'model').mkdir(parents=True)
    (out / 'model/meshes').symlink_to(tmp_path / 'missing-old-install')
    scene.build(out=out, model_dir=model)
    link = out / 'model/meshes'
    assert link.resolve() == model / 'meshes' and not Path(os.readlink(link)).is_absolute()
    assert (out / 'worlds/field.wbt').read_text().count('children [ Box { size') == 707
    assert scene.read_cloud(out / 'map.pcd').shape == (193447, 3)
    assert scene.read_map(out / 'map.yaml')[1].sum() == 9362
    assert (out / 'controllers/field/trial.py').is_file()
    proto = (out / 'model/MiniAkmMid360.proto').read_text()
    assert proto.count('maxVelocity 18.0') == 4
    raw = (out / 'web3d.bin').read_bytes()
    head = json.loads(raw[4:4 + int.from_bytes(raw[:4], 'little')])
    assert head['points'] > 0 and all(p['count'] > 0 for p in head['parts'])
    assert {p['name'] for p in head['parts']} == {
        'body', 'left_link', 'right_link', 'lb_link', 'rb_link', 'lf_link', 'rf_link', 'human', 'walls'}


def test_optional_local_mesh_must_match_original(tmp_path, monkeypatch):
    import pytest

    monkeypatch.setenv('WHEELTEC_MESH_DIR', str(tmp_path))
    (tmp_path / 'base_link.STL').write_bytes(b'wrong model')
    with pytest.raises(ValueError, match='SHA-256 mismatch'):
        scene.prepare_vehicle.prepare(tmp_path / 'protos')
    assert not (tmp_path / 'protos/MiniAkmMid360.proto').exists()


def test_web_mesh_keeps_part_positions_and_wheels_separate(tmp_path):
    import json
    import web3d
    proto = tmp_path/'car.proto'
    proto.write_text('''PROTO Car [ field SFVec3f translation 0 0 0 ] { Robot { translation IS translation children [
      Pose { translation 0 0 .1 rotation 0 0 1 1.5707963 children [ Shape { appearance DEF grey PBRAppearance { baseColor .5 .5 .5 }
        geometry Box { size .2 .1 .02 } } ] }
      HingeJoint { jointParameters HingeJointParameters { anchor -.07 .08 .016 } endPoint Solid { translation -.07 .08 .016
        name "lb_link" children [ Shape { appearance USE grey geometry Cylinder { radius .03 height .02 } } ] } } ] } }''')
    parts = {name: (parent, pivot, shapes) for name, parent, pivot, shapes in web3d.car(proto)}
    body = parts['body'][2][0][0].reshape(-1, 3)
    np.testing.assert_allclose(np.ptp(body, axis=0), (.1, .2, .02), atol=1e-6)  # turned by 90 degrees
    np.testing.assert_allclose(parts['lb_link'][1], (-.07, .08, .016))
    assert abs(parts['lb_link'][2][0][0]).max() < .031  # drawn around its own hub
    figure = np.concatenate([t.reshape(-1, 3) for t, _ in web3d.human()])
    assert np.isfinite(figure).all() and 1.65 < figure[:, 2].max() < 1.8 and figure[:, 2].min() > -.03
    web3d.write(tmp_path/'m.bin', proto, [[(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]], np.zeros((3, 3)))
    raw = (tmp_path/'m.bin').read_bytes()
    size = int.from_bytes(raw[:4], 'little')
    head = json.loads(raw[4:4+size])
    assert len(raw) == 4+size+head['vertices']*16+3*12 and head['parts'][-1]['count'] == 6


if __name__ == '__main__':
    unittest.main()
