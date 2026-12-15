#!/usr/bin/env python3
"""Record a Gazebo camera topic (default /observer_camera; also /chase_camera)
to numbered PNG frames
while the mission flies; useful for the report or when running headless.
Turn frames into a video with:
    ffmpeg -framerate 8 -i results/observer/%05d.png -pix_fmt yuv420p results/inspection.mp4
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "mission"))
from camera_capture import GzCamera  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--topic", default="/observer_camera")
ap.add_argument("--out", default="results/observer")
ap.add_argument("--duration", type=float, default=900, help="seconds to record")
a = ap.parse_args()

cam = GzCamera(a.topic)
os.makedirs(a.out, exist_ok=True)
end, i = time.time() + a.duration, 0
print(f"recording {cam.topic} -> {a.out} (Ctrl+C to stop)")
try:
    while time.time() < end:
        cam.capture(os.path.join(a.out, f"{i:05d}.png"), timeout=30)
        i += 1
except KeyboardInterrupt:
    pass
print(f"{i} frames")
