"""Map editor file handling: originals stay untouched and bad input is rejected."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent/'scripts'))
from edit_map import Maps, read_pgm

YAML = 'image: room.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.5, -2, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25'
PGM = b'P5\n# made by map_saver\n3 2\n255\n'+bytes([0, 205, 254, 254, 254, 10])


@pytest.fixture
def maps(tmp_path):
    (tmp_path/'room.yaml').write_text(YAML)
    (tmp_path/'room.pgm').write_bytes(PGM)
    (tmp_path/'room.pcd').write_bytes(b'cloud')
    return Maps(tmp_path)


def test_load(maps):
    data = maps.load('room')
    assert (data['width'], data['height'], data['resolution'], data['origin']) == (3, 2, .05, [-1.5, -2, 0])
    assert data['pixels'] == bytes([0, 205, 254, 254, 254, 10]) and not data['edited']  # 10 is not a newline


def test_save_keeps_original_then_updates_the_edited_copy(maps):
    assert maps.save('room', bytes([254]*6)) == 'room_edited'
    assert (maps.folder/'room.pgm').read_bytes() == PGM and (maps.folder/'room.yaml').read_text() == YAML
    assert (maps.folder/'room_edited.pgm').read_bytes() == b'P5\n3 2\n255\n'+bytes([254]*6)
    assert (maps.folder/'room_edited.yaml').read_text() == (
        YAML.replace('room.pgm', 'room_edited.pgm').replace('0.25', '0.196'))
    assert (maps.folder/'room_edited.pcd').read_bytes() == b'cloud'
    assert maps.save('room_edited', bytes([0]*6)) == 'room_edited'
    assert read_pgm((maps.folder/'room_edited.pgm').read_bytes()) == (3, 2, bytes(6))
    assert maps.save('room', bytes([205]*6)) == 'room_edited2'  # a new edit never replaces an earlier one
    assert not list(maps.folder.glob('.*.tmp'))


@pytest.mark.parametrize('name,pixels', [('room', bytes(5)), ('room', bytes([7]*6)), ('../room', bytes(6)), ('', bytes(6))])
def test_bad_saves_rejected(maps, name, pixels):
    before = sorted(p.name for p in maps.folder.iterdir())
    with pytest.raises(ValueError):
        maps.save(name, pixels)
    assert sorted(p.name for p in maps.folder.iterdir()) == before


@pytest.mark.parametrize('blob', [b'P2\n1 1\n255\n0', b'P5\n3 2\n255\n\0', b'P5\n1 1\n65535\n\0\0', b''])
def test_bad_pgm_rejected(blob):
    with pytest.raises(ValueError):
        read_pgm(blob)


def test_saved_gray_is_read_as_unknown_by_map_server(maps):
    """nav2_map_server: occ = 1 - shade; occ < free_thresh is free, occ > occupied_thresh occupied."""
    text = (maps.folder/(maps.save('room', bytes([0, 205, 254]*2))+'.yaml')).read_text()
    threshold = dict(line.split(': ') for line in text.splitlines() if 'thresh' in line)
    free, occupied = float(threshold['free_thresh']), float(threshold['occupied_thresh'])
    assert not (1-205/255 < free or 1-205/255 > occupied)
    assert 1-254/255 < free and 1-0/255 > occupied
