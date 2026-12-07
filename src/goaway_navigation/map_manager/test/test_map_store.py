import os

from map_manager import migrate
from map_manager.map_store import (folder_hash, is_map_id, map_yaml_text, MapStore,
                                   new_map_id, read_yaml)
import pytest

PNG = b'\x89PNG\r\n\x1a\n' + b'\x00' * 16


def put(folder, map_id, name='m', png=PNG):
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, f'{map_id}.png'), 'wb') as f:
        f.write(png)
    with open(os.path.join(folder, f'{map_id}.yaml'), 'w') as f:
        f.write(map_yaml_text(map_id, name, '2026-12-07T00:00:00Z', 0.05, [1, 2, 0]))


@pytest.fixture
def store(tmp_path):
    return MapStore(str(tmp_path))


def test_map_id():
    assert is_map_id(new_map_id())
    for bad in ('abc', '../x', new_map_id().upper(), new_map_id() + '.png', None):
        assert not is_map_id(bad)


def test_yaml_round_trip(tmp_path):
    map_id = new_map_id()
    for name in ('no', '123', 'lvl_1'):
        put(str(tmp_path), map_id, name)
        meta = read_yaml(os.path.join(tmp_path, f'{map_id}.yaml'))
        assert meta['name'] == name
        assert meta['map_id'] == map_id
        assert meta['image'] == f'{map_id}.png'
        assert meta['origin'] == [1.0, 2.0, 0.0]


def test_resolve_prefers_c2(store):
    a, b = new_map_id(), new_map_id()
    put(store.png_dir, a, 'local_a')
    put(store.png_dir, b, 'local_b')
    put(store.c2_dir, b, 'c2_b')
    assert store.resolve(a)[1] == 'local'
    assert store.resolve(b)[1] == 'c2'
    assert store.name_of(b) == 'c2_b'
    assert store.resolve(new_map_id()) is None
    assert store.resolve('../png/x') is None
    assert [(m['map_id'], m['source']) for m in store.list_maps()] == [(b, 'c2'), (a, 'local')]


def test_half_pair_is_not_a_map(store):
    a = new_map_id()
    put(store.png_dir, a)
    os.remove(os.path.join(store.png_dir, f'{a}.png'))
    assert store.resolve(a) is None


def test_hash(store):
    assert store.graph_maps_hash() == ''
    a, b = new_map_id(), new_map_id()
    put(store.c2_dir, a)
    put(store.c2_dir, b)
    h1 = store.graph_maps_hash()
    assert len(h1) == 64
    put(store.c2_dir, b, png=PNG + b'x')
    assert store.graph_maps_hash() != h1


def serve(folder):
    def fetch(url, _timeout):
        with open(os.path.join(folder, url.rsplit('/', 1)[1]), 'rb') as f:
            return f.read()
    return fetch


def test_sync(store, tmp_path):
    src = str(tmp_path / 'served')
    a, b = new_map_id(), new_map_id()
    put(src, a, 'a')
    put(src, b, 'b')
    want = folder_hash(src)

    ok, msg, got = store.sync_c2('http://c2', [a, b], want, fetch=serve(src))
    assert ok, msg
    assert got == want == store.graph_maps_hash()

    # Up to date: nothing fetched.
    def no_fetch(url, _t):
        raise AssertionError(f'fetched {url}')
    ok, msg, _ = store.sync_c2('http://c2', [a, b], want, fetch=no_fetch)
    assert ok and 'up to date' in msg

    # Wrong hash: old folder kept.
    ok, msg, got = store.sync_c2('http://c2', [a], 'f' * 64, fetch=serve(src))
    assert not ok and 'mismatch' in msg
    assert got == want == store.graph_maps_hash()
    assert not os.path.exists(store.c2_dir + '.tmp')

    # Download failure: old folder kept.
    def broken(url, _t):
        raise OSError('unreachable')
    ok, msg, _ = store.sync_c2('http://c2', [a], 'f' * 64, fetch=broken)
    assert not ok and store.graph_maps_hash() == want

    # Empty set empties the folder.
    ok, msg, got = store.sync_c2('http://c2', [], '', fetch=serve(src))
    assert ok and got == '' and store.list_maps() == []


def test_sync_rejects_bad_ids(store):
    ok, msg, _ = store.sync_c2('http://c2', ['../evil'], 'x', fetch=None)
    assert not ok and 'not a map_id' in msg


def test_recover_interrupted_swap(store):
    a = new_map_id()
    put(store.c2_dir + '.old', a)
    os.makedirs(store.c2_dir + '.tmp')
    store.recover_c2()
    assert store.resolve(a)[1] == 'c2'
    assert not os.path.exists(store.c2_dir + '.tmp')


def test_migrate(store):
    os.makedirs(store.png_dir)
    os.makedirs(store.slam_dir)
    with open(os.path.join(store.png_dir, 'lvl1.png'), 'wb') as f:
        f.write(PNG)
    with open(os.path.join(store.png_dir, 'lvl1.yaml'), 'w') as f:
        f.write('image: lvl1.png\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n'
                'pois:\n  - name: door\n    created_at: x\n')
    for ext in ('posegraph', 'data', 'png'):
        open(os.path.join(store.slam_dir, f'lvl1.{ext}'), 'w').close()
    with open(os.path.join(store.slam_dir, 'lvl1.yaml'), 'w') as f:
        f.write('image: lvl1.png\nresolution: 0.05\norigin: [0, 0, 0]\n')

    assert migrate.main(['--maps-dir', store.root]) == 0   # dry run
    assert os.path.exists(os.path.join(store.png_dir, 'lvl1.png'))

    assert migrate.main(['--maps-dir', store.root, '--apply']) == 0
    maps = store.list_maps()
    assert len(maps) == 1 and maps[0]['name'] == 'lvl1'
    map_id = maps[0]['map_id']
    meta = read_yaml(maps[0]['yaml'])
    assert meta['image'] == f'{map_id}.png' and meta['resolution'] == 0.05
    assert meta['pois'] == [{'name': 'door', 'created_at': 'x'}]
    for ext in ('posegraph', 'data', 'png', 'yaml'):
        assert os.path.exists(os.path.join(store.slam_dir, f'{map_id}.{ext}'))
    assert migrate.plan(store) == []
