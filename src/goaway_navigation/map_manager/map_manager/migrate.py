"""Give every name-keyed map in <maps_dir>/png a map_id (dry run unless --apply).

    ros2 run map_manager migrate_maps_to_uuid [--maps-dir ~/.htxgrrt/maps] [--apply]

png/<name>.png + .yaml   -> png/<id>.png + .yaml (image: <id>.png, map_id, name, created_at)
png/<name>_snapshots/    -> png/<id>_snapshots/
slam/<name>.*            -> slam/<id>.* (its yaml rewritten the same way)
The old name becomes the display name; created_at is the png's modification time.
"""

import argparse
import datetime
import os

from map_manager.map_store import (is_map_id, is_map_name, MapStore, new_map_id,
                                   rewrite_yaml_identity, write_atomic)

SLAM_EXTS = ('png', 'posegraph', 'data')


def _mtime_iso(path):
    t = datetime.datetime.fromtimestamp(os.path.getmtime(path), datetime.timezone.utc)
    return t.strftime('%Y-%m-%dT%H:%M:%SZ')


def plan(store):
    """[(name, map_id)] for every png/<name> pair that has no map_id yet."""
    try:
        files = os.listdir(store.png_dir)
    except OSError:
        return []
    names = sorted(f[:-5] for f in files if f.endswith('.yaml'))
    return [(n, new_map_id()) for n in names
            if not is_map_id(n) and f'{n}.png' in files]


def migrate_one(store, name, map_id, apply):
    steps = []
    png_yaml = os.path.join(store.png_dir, f'{name}.yaml')
    created = _mtime_iso(os.path.join(store.png_dir, f'{name}.png'))
    display = name if is_map_name(name) else 'migrated_map'

    def move(src, dst):
        if os.path.exists(src):
            steps.append(f'  {os.path.relpath(src, store.root)} -> '
                         f'{os.path.relpath(dst, store.root)}')
            if apply:
                os.replace(src, dst)

    def rewrite(src, dst):
        if os.path.exists(src):
            steps.append(f'  {os.path.relpath(src, store.root)} -> '
                         f'{os.path.relpath(dst, store.root)} (identity keys)')
            if apply:
                with open(src) as f:
                    text = f.read()
                write_atomic(dst, rewrite_yaml_identity(text, map_id, display, created))
                os.remove(src)

    move(os.path.join(store.png_dir, f'{name}.png'), os.path.join(store.png_dir, f'{map_id}.png'))
    rewrite(png_yaml, os.path.join(store.png_dir, f'{map_id}.yaml'))
    move(os.path.join(store.png_dir, f'{name}_snapshots'),
         os.path.join(store.png_dir, f'{map_id}_snapshots'))
    for ext in SLAM_EXTS:
        move(os.path.join(store.slam_dir, f'{name}.{ext}'),
             os.path.join(store.slam_dir, f'{map_id}.{ext}'))
    rewrite(os.path.join(store.slam_dir, f'{name}.yaml'),
            os.path.join(store.slam_dir, f'{map_id}.yaml'))
    return steps


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--maps-dir', default='~/.htxgrrt/maps')
    parser.add_argument('--apply', action='store_true', help='make the changes (default: dry run)')
    args = parser.parse_args(argv)

    store = MapStore(args.maps_dir)
    todo = plan(store)
    if not todo:
        print(f'nothing to migrate in {store.png_dir}')
        return 0
    print(f'{"Migrating" if args.apply else "DRY RUN, would migrate"} {len(todo)} maps '
          f'in {store.root}:')
    for name, map_id in todo:
        print(f'{name} -> {map_id}')
        for step in migrate_one(store, name, map_id, args.apply):
            print(step)
    if not args.apply:
        print('re-run with --apply to make these changes')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
