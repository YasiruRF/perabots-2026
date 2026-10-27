"""Optional live-debug output (off by default, so evaluation is unaffected).

PERABOTS_DEBUG=<file>  write snapshots (map, pose, path, camera frame...) for tools/slam_viewer.py
PERABOTS_LOG=<n>       print one line with every value to the Webots console every n control steps
Example:
    PERABOTS_DEBUG=$HOME/perabots_slam.json PERABOTS_LOG=1 webots PeraBots_UC/worlds/Arena.wbt
Any I/O error silently disables the file output.
"""

import base64
import json
import os

PUBLISH_EVERY = 4   # control steps between snapshots


class DebugView:
    def __init__(self):
        self.path = os.environ.get('PERABOTS_DEBUG') or None
        try:
            self.log_every = int(os.environ.get('PERABOTS_LOG') or 0)
        except ValueError:
            self.log_every = 0
        self._n = 0
        self._logn = 0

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

    def log_due(self):
        if self.log_every <= 0:
            return False
        self._logn += 1
        return self._logn % self.log_every == 0

    @staticmethod
    def log(line):
        print(line, flush=True)


def encode_image(bgra, w, h):
    """Camera BGRA bytes -> base64 PPM (stdlib-only; Tk can load it directly)."""
    rgb = bytearray(3 * w * h)
    rgb[0::3], rgb[1::3], rgb[2::3] = bgra[2::4], bgra[1::4], bgra[0::4]
    return base64.b64encode(b'P6 %d %d 255\n' % (w, h) + bytes(rgb)).decode('ascii')
