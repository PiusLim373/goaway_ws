"""Missions on the robot's disk: <root>/<mission_id>/state.json, and a folder per photo set."""

import json
import os
from pathlib import Path
import re
import shutil

STATE = 'state.json'
NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,64}$')


def sync(folder):
    """Without this a rename may still be lost for some seconds."""
    fd = os.open(folder, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


class Store:

    def __init__(self, root):
        self.root = Path(root).expanduser()

    def folder(self, mission_id, key=None):
        """Where a mission (or one of its photo sets) lives; the mission's folder is made."""
        for name in (mission_id, key):
            if name is not None and not (isinstance(name, str) and NAME_RE.match(name)):
                raise ValueError(f'bad name {name!r}')
        home = self.root / mission_id
        home.mkdir(parents=True, exist_ok=True)
        return home if key is None else home / key

    def save(self, m):
        """Replace the mission's state in one step: a power cut leaves the old one."""
        path = self.folder(m['mission_id']) / STATE
        tmp, new = path.with_name(STATE + '.tmp'), not path.exists()
        with open(tmp, 'w') as f:
            json.dump(m, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        sync(path.parent)
        if new:
            sync(self.root)

    def load(self):
        """Every mission that can be read; a broken file is set aside."""
        out = []
        for path in sorted(self.root.glob(f'*/{STATE}')):
            try:
                m = json.loads(path.read_text())
                if not isinstance(m, dict) or m.get('mission_id') != path.parent.name:
                    raise ValueError('not a mission')
            except (OSError, ValueError):
                self._set_aside(path)
                continue
            out.append(m)
        return out

    def set_aside(self, mission_id):
        self._set_aside(self.folder(mission_id) / STATE)

    @staticmethod
    def _set_aside(path):
        try:
            os.replace(path, path.with_name(STATE + '.broken'))
        except OSError:
            pass

    def drop(self, mission_id):
        shutil.rmtree(self.folder(mission_id), ignore_errors=True)
