"""Optional live-debug output for tools/slam_viewer.py (a separate window; the controller opens no GUI).

Off unless the environment variable PERABOTS_DEBUG is set to a file path, e.g.
    PERABOTS_DEBUG=$HOME/perabots_slam.json webots worlds/Arena.wbt
so nothing is written during evaluation. Any I/O error silently disables it.
"""

import json
import os

PUBLISH_EVERY = 4   # control steps between snapshots


class DebugView:
    def __init__(self):
        self.path = os.environ.get('PERABOTS_DEBUG') or None
        self._n = 0

    @property
    def enabled(self):
        return self.path is not None

    def due(self):
        if self.path is None:
            return False
        self._n += 1
        return self._n % PUBLISH_EVERY == 0

    def publish(self, snapshot):
        try:
            tmp = self.path + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(snapshot, f)
            os.replace(tmp, self.path)
        except Exception:
            self.path = None
