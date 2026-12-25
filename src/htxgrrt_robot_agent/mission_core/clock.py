"""The robot's clock: right or wrong, and set right at any moment (it may boot without network)."""

from pathlib import Path
import time

STEP_SEC = 2.0
BOOT_ID = Path('/proc/sys/kernel/random/boot_id')


def boot_id():
    try:
        return BOOT_ID.read_text().strip()
    except OSError:
        return 'unknown'


class Clock:
    """
    now() for what people read, mono() for measuring.

    now() runs evenly until step() takes over a change of the wall clock. `tag` names the clock a
    time was read from: another one after a step or a reboot.
    """

    def __init__(self, wall=time.time, mono=time.monotonic, boot=None):
        self._wall = wall
        self.mono = mono
        self.boot = (boot or boot_id())[:8]
        self.offset = wall() - mono()

    @property
    def tag(self):
        return f'{self.boot}_{round(self.offset)}'

    def now(self):
        return self.mono() + self.offset

    def step(self):
        """How far the wall clock was set since the last call; 0.0 if it was not."""
        offset = self._wall() - self.mono()
        moved = offset - self.offset
        if abs(moved) <= STEP_SEC:
            return 0.0
        self.offset = offset
        return moved
