"""mission_core is a copy: change it in htxgrrt_c2, then run devops/sync_mission_core.sh there."""

import hashlib
from pathlib import Path

COPY = Path(__file__).resolve().parents[1] / 'mission_core'


def test_the_copy_matches_its_source_hash():
    files = sorted(COPY.glob('*.py'), key=lambda p: p.name)
    assert len(files) >= 4
    text = b''.join(p.read_bytes() for p in files)
    assert hashlib.sha256(text).hexdigest() == (COPY / 'SOURCE_HASH').read_text().strip(), \
        'mission_core was edited here'
