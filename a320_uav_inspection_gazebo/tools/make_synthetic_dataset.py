#!/usr/bin/env python3
"""Generate the synthetic aircraft-defect dataset (Roboflow YOLOv8 layout).

    python3 tools/make_synthetic_dataset.py --out datasets/synthetic_defects

Optional --backgrounds DIR: folder of drone/Gazebo photos into which skin
patches are pasted (domain mixing)."""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from aeroinspect.synthetic_defects import build_dataset  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--out", default="datasets/synthetic_defects")
ap.add_argument("--train", type=int, default=1500)
ap.add_argument("--valid", type=int, default=250)
ap.add_argument("--test", type=int, default=100)
ap.add_argument("--size", type=int, default=640)
ap.add_argument("--seed", type=int, default=0)
ap.add_argument("--backgrounds", default=None)
a = ap.parse_args()
counts = build_dataset(a.out, a.train, a.valid, a.test, a.size, a.seed, a.backgrounds)
print("wrote", a.out, "instances per class:", counts)
