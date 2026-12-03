from threading import Lock
from uuid import uuid4


class Inventory:
    """Keep a snapshot of the latest complete report for each QR kind."""

    def __init__(self):
        self._lock = Lock()
        self._entries = {}
        self._version = uuid4().hex

    def store(self, entries):
        with self._lock:
            updates = {entry.kind: entry for entry in entries}
            if any(self._entries.get(kind) != entry for kind, entry in updates.items()):
                self._entries.update(updates)
                self._version = uuid4().hex
                return True
            return False

    def snapshot(self):
        with self._lock:
            return self._version, [self._entries[kind] for kind in sorted(self._entries)]


def missing_mask(reports):
    received = sum(1 << kind for kind in {report.kind for report in reports})
    return 0b111 & ~received
