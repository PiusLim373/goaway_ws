"""Turns "what is wrong right now", asked every few seconds, into one detection per incident."""


class Watcher:

    def __init__(self, clear_sec):
        """clear_sec: a kind must be gone this long before it counts as a new incident."""
        self._clear_sec = clear_sec
        self.on = False
        self.detect = ()
        self._active = {}       # kind -> since when it is gone, None while it lasts

    def switch(self, on, detect):
        self.on, self.detect = on, tuple(detect)
        if not on:
            self._active = {}

    def seen(self, detections, now):
        """Take one answer (None: the VA did not answer). The detections that are new."""
        if not self.on:
            return []
        if detections is None:
            self._active = dict.fromkeys(self._active)      # nobody knows, so not gone
            return []
        found = {}
        for d in detections:
            if d.kind in self.detect:
                found.setdefault(d.kind, d)
        for kind in list(self._active):
            if kind in found:
                self._active[kind] = None
            elif self._active[kind] is None:
                self._active[kind] = now
            elif now - self._active[kind] >= self._clear_sec:
                del self._active[kind]
        new = [d for kind, d in found.items() if kind not in self._active]
        self._active.update(dict.fromkeys(d.kind for d in new))
        return new
