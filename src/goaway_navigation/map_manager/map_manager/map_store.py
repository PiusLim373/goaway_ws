"""The map store: maps keyed by map_id (a uuid), with a display name in the yaml.

    <root>/png/<map_id>.png + .yaml     local maps (editor, upload, mapping sessions)
    <root>/slam/<map_id>.*              slam_toolbox pose graph + the untouched copy
    <root>/c2/<map_id>.png + .yaml      maps synced from the C2, read-only, replaced as a whole

The yaml holds map_server's keys plus map_id, name and created_at (map_server ignores those).
name is quoted: a bare `no` or `123` would read back as a bool / int.
A map_id is only ever used as a file name after is_map_id() passed: that check is the whole
path-traversal defence. Lookups try c2/ first, then png/.

graph_maps_hash = sha256 of the sorted lines "<map_id>:<sha256 png>:<sha256 yaml>\\n" over the
pairs in c2/ ('' when there are none). The C2 computes the same over the maps it wants.
"""

import datetime
import hashlib
import os
import re
import shutil
import urllib.request
import uuid

import yaml

MAP_ID_RE = re.compile(r'^[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}$')
MAP_NAME_RE = re.compile(r'^[A-Za-z0-9_]+$')

SOURCE_LOCAL = 'local'
SOURCE_C2 = 'c2'

# Greys and thresholds as ui_backend.js: map_server reads occ = (255 - pixel) / 255.
OCCUPIED_THRESH, FREE_THRESH = 0.65, 0.15

IDENTITY_KEYS = ('map_id', 'name', 'created_at')


def is_map_id(value):
    return isinstance(value, str) and bool(MAP_ID_RE.match(value))


def is_map_name(value):
    return isinstance(value, str) and bool(MAP_NAME_RE.match(value))


def new_map_id():
    return str(uuid.uuid4())


def now_iso():
    return datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def short_id(map_id):
    return map_id[:8] if map_id else ''


def map_yaml_text(map_id, name, created_at, resolution, origin,
                  occupied_thresh=OCCUPIED_THRESH, free_thresh=FREE_THRESH):
    """The yaml every writer produces. origin = [x, y, yaw]."""
    ox, oy, oyaw = (list(origin) + [0.0, 0.0, 0.0])[:3]
    return '\n'.join([
        f'image: {map_id}.png',
        'mode: trinary',
        f'resolution: {resolution:.6g}',
        f'origin: [{ox:.6f}, {oy:.6f}, {oyaw:.6f}]',
        'negate: 0',
        f'occupied_thresh: {occupied_thresh}',
        f'free_thresh: {free_thresh}',
        f'map_id: {map_id}',
        f"name: '{name}'",
        f"created_at: '{created_at}'",
    ]) + '\n'


def rewrite_yaml_identity(text, map_id, name, created_at):
    """Point `image:` at <map_id>.png and set the identity keys, keeping every other line."""
    out = []
    for line in text.splitlines():
        # Top-level keys only: nested ones (e.g. a POI's name) stay as they are.
        key = line.split(':', 1)[0] if line[:1] not in (' ', '\t', '-', '#') else ''
        if key == 'image':
            out.append(f'image: {map_id}.png')
        elif key not in IDENTITY_KEYS:
            out.append(line)
    while out and not out[-1].strip():
        out.pop()
    out += [f'map_id: {map_id}', f"name: '{name}'", f"created_at: '{created_at}'"]
    return '\n'.join(out) + '\n'


def read_yaml(path):
    """The yaml as a dict, {} when unreadable."""
    try:
        with open(path) as f:
            data = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        return {}
    return data if isinstance(data, dict) else {}


def write_atomic(path, data):
    """tmp + rename, so map_server never reads half a file."""
    tmp = path + '.tmp'
    with open(tmp, 'wb' if isinstance(data, bytes) else 'w') as f:
        f.write(data)
    os.replace(tmp, path)


def file_sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def pair_ids(folder):
    """map_ids with both <id>.png and <id>.yaml in folder, sorted."""
    try:
        names = os.listdir(folder)
    except OSError:
        return []
    ids = {n[:-4] for n in names if n.endswith('.png') and is_map_id(n[:-4])}
    return sorted(i for i in ids if f'{i}.yaml' in names)


def folder_hash(folder):
    """graph_maps_hash of a folder ('' when it holds no pairs)."""
    lines = [f'{i}:{file_sha256(os.path.join(folder, i + ".png"))}:'
             f'{file_sha256(os.path.join(folder, i + ".yaml"))}\n' for i in pair_ids(folder)]
    if not lines:
        return ''
    return hashlib.sha256(''.join(lines).encode()).hexdigest()


class MapStore:

    def __init__(self, root):
        self.root = os.path.expanduser(root)
        self.png_dir = os.path.join(self.root, 'png')
        self.slam_dir = os.path.join(self.root, 'slam')
        self.c2_dir = os.path.join(self.root, 'c2')

    def resolve(self, map_id):
        """(yaml_path, source) of a map, or None. c2/ first: its ids come from the C2."""
        if not is_map_id(map_id):
            return None
        for folder, source in ((self.c2_dir, SOURCE_C2), (self.png_dir, SOURCE_LOCAL)):
            yaml_path = os.path.join(folder, f'{map_id}.yaml')
            if (os.path.isfile(yaml_path)
                    and os.path.isfile(os.path.join(folder, f'{map_id}.png'))):
                return yaml_path, source
        return None

    def exists(self, map_id):
        return self.resolve(map_id) is not None

    def name_of(self, map_id):
        """The map's display name, '' when unknown."""
        found = self.resolve(map_id)
        if found is None:
            return ''
        return str(read_yaml(found[0]).get('name', '') or '')

    def label(self, map_id):
        """'name (id8)' for messages an operator reads."""
        name = self.name_of(map_id)
        return f'{name} ({short_id(map_id)})' if name else f"'{map_id}'"

    def list_maps(self):
        """Every map: dicts with map_id, name, source, yaml. c2/ entries first."""
        out, seen = [], set()
        for folder, source in ((self.c2_dir, SOURCE_C2), (self.png_dir, SOURCE_LOCAL)):
            for map_id in pair_ids(folder):
                if map_id in seen:
                    continue
                seen.add(map_id)
                yaml_path = os.path.join(folder, f'{map_id}.yaml')
                meta = read_yaml(yaml_path)
                out.append({'map_id': map_id, 'name': str(meta.get('name', '') or ''),
                            'source': source, 'yaml': yaml_path})
        return out

    def graph_maps_hash(self):
        return folder_hash(self.c2_dir)

    # -- the C2 sync ------------------------------------------------------------

    def recover_c2(self):
        """Undo a swap cut short (c2.old without c2) and drop a leftover download."""
        old, tmp = self.c2_dir + '.old', self.c2_dir + '.tmp'
        if os.path.isdir(old):
            if os.path.isdir(self.c2_dir):
                shutil.rmtree(old, ignore_errors=True)
            else:
                os.replace(old, self.c2_dir)
        if os.path.isdir(tmp):
            shutil.rmtree(tmp, ignore_errors=True)

    def sync_c2(self, base_url, map_ids, expected_hash, timeout=10.0, fetch=None):
        """Make c2/ hold exactly map_ids, downloaded from <base_url>/<map_id>.png and .yaml.

        Returns (ok, message, graph_maps_hash). Nothing is downloaded when c2/ already hashes
        to expected_hash. Any failure leaves the old folder in place.
        """
        fetch = fetch or _http_fetch
        ids = sorted(set(map_ids))
        bad = [i for i in ids if not is_map_id(i)]
        if bad:
            return False, f'not a map_id: {bad[0]!r}', self.graph_maps_hash()
        if ids and not expected_hash:
            return False, 'expected_hash is required', self.graph_maps_hash()

        current = self.graph_maps_hash()
        if current == expected_hash and pair_ids(self.c2_dir) == ids:
            return True, f'{len(ids)} C2 maps already up to date', current

        self.recover_c2()
        tmp = self.c2_dir + '.tmp'
        os.makedirs(tmp)
        try:
            for map_id in ids:
                for ext in ('png', 'yaml'):
                    data = fetch(f'{base_url.rstrip("/")}/{map_id}.{ext}', timeout)
                    write_atomic(os.path.join(tmp, f'{map_id}.{ext}'), data)
                meta = read_yaml(os.path.join(tmp, f'{map_id}.yaml'))
                if meta.get('map_id', map_id) != map_id:
                    raise ValueError(f'{map_id}.yaml says map_id {meta.get("map_id")}')
            got = folder_hash(tmp)
            if got != expected_hash:
                raise ValueError(f'hash mismatch: got {got[:12] or "(empty)"}, '
                                 f'expected {expected_hash[:12] or "(empty)"}')
        except Exception as exc:  # noqa: BLE001 -- any failure keeps the old folder
            shutil.rmtree(tmp, ignore_errors=True)
            return False, f'C2 map sync failed: {exc}', current

        old = self.c2_dir + '.old'
        if os.path.isdir(self.c2_dir):
            os.replace(self.c2_dir, old)
        os.replace(tmp, self.c2_dir)
        shutil.rmtree(old, ignore_errors=True)
        return True, f'synced {len(ids)} C2 maps', self.graph_maps_hash()


def _http_fetch(url, timeout):
    with urllib.request.urlopen(url, timeout=timeout) as resp:  # noqa: S310 -- C2 url
        return resp.read()
