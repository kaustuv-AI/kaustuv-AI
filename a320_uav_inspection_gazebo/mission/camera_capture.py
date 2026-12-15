"""Grab frames from a Gazebo camera topic using gz-transport Python bindings.

Works with Gazebo Harmonic (gz.transport13 / gz.msgs10). If the bindings are
not installed the mission still flies; it only skips the photos.
Run stand-alone to save one frame:  python3 camera_capture.py /topic out.png
"""
import os
import sys
import threading
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.image_pb2 import Image
    HAVE_GZ = True
except ImportError:  # pragma: no cover - depends on install
    HAVE_GZ = False


def _save(width, height, fmt, data, path):
    """Save raw RGB/RGBA/mono pixels; PNG if Pillow exists, else PPM/PGM."""
    channels = {1: 1, 3: 3, 4: 4}.get(fmt, 3)  # L_INT8=1, RGB_INT8=3, RGBA_INT8=4
    try:
        from PIL import Image as PILImage
        mode = {1: "L", 3: "RGB", 4: "RGBA"}[channels]
        PILImage.frombytes(mode, (width, height), bytes(data)).convert("RGB").save(path)
        return path
    except ImportError:
        base = os.path.splitext(path)[0]
        if channels == 1:
            path = base + ".pgm"
            header, pixels = b"P5", bytes(data)
        else:
            path = base + ".ppm"
            header = b"P6"
            pixels = bytes(data) if channels == 3 else bytes(
                b for i, b in enumerate(data) if i % 4 != 3)
        with open(path, "wb") as f:
            f.write(header + f"\n{width} {height}\n255\n".encode() + pixels)
        return path


class GzCamera:
    def __init__(self, topic=None, discover_timeout=10.0):
        if not HAVE_GZ:
            raise RuntimeError("gz.transport13 Python bindings not available "
                               "(install python3-gz-transport13 / gz-transport13-python)")
        self.node = Node()
        self.topic = topic or self._discover(discover_timeout)
        self._lock = threading.Lock()
        self._frame = None
        self._count = 0
        if not self.node.subscribe(Image, self.topic, self._cb):
            raise RuntimeError(f"could not subscribe to {self.topic}")

    def _discover(self, timeout):
        """Find the inspection camera image topic."""
        end = time.time() + timeout
        while time.time() < end:
            topics = self.node.topic_list()
            for pref in ("inspection_camera", "camera", "/image"):
                hits = [t for t in topics if t.endswith(pref) and "info" not in t]
                if hits:
                    return hits[0]
            time.sleep(0.5)
        raise RuntimeError("no camera image topic found (is Gazebo running?)")

    def _cb(self, msg):
        with self._lock:
            self._frame = (msg.width, msg.height, msg.pixel_format_type, msg.data)
            self._count += 1

    def capture(self, path, timeout=10.0):
        """Wait for a frame newer than 'now' and save it. Returns saved path."""
        with self._lock:
            start = self._count
        end = time.time() + timeout
        while time.time() < end:
            with self._lock:
                # need 2 new frames: the first may have been rendered mid-motion
                if self._count >= start + 2 and self._frame is not None:
                    w, h, fmt, data = self._frame
                    break
            time.sleep(0.05)
        else:
            raise TimeoutError(f"no image on {self.topic} within {timeout}s")
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        return _save(w, h, fmt, data, path)


if __name__ == "__main__":
    topic = sys.argv[1] if len(sys.argv) > 1 and sys.argv[1] != "auto" else None
    out = sys.argv[2] if len(sys.argv) > 2 else "frame.png"
    cam = GzCamera(topic)
    print("topic:", cam.topic)
    print("saved:", cam.capture(out, timeout=60))
