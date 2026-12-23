"""YOLOv8 defect detector (Ultralytics), offline on the drone's companion computer.

* weights: aeroinspect/models/defects.pt (made by tools/train_yolo.py from the
  Roboflow aircraft-defect dataset, or from the synthetic set for testing)
* class names of any dataset are mapped to the report categories below, so a
  Roboflow export with e.g. "Crack", "dent", "missing-head", "rust" works as is
* large photos (> 1600 px) are processed in overlapping 1280 px tiles so that
  small defects are not lost by down-scaling
"""
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WEIGHTS = os.path.join(HERE, "models", "defects.pt")

CATEGORIES = ["crack", "dent", "corrosion", "missing_fastener", "scratch", "paint_damage", "other"]
LABELS = {"crack": "Crack", "dent": "Dent", "corrosion": "Corrosion", "missing_fastener": "Missing Fastener",
          "scratch": "Scratch", "paint_damage": "Paint Damage", "other": "Other"}
_ALIASES = [
    (r"crack", "crack"),
    (r"dent|deform|buckl", "dent"),
    (r"corros|rust|oxid|pitting", "corrosion"),
    (r"missing|rivet|fastener|screw|bolt|loose|head", "missing_fastener"),
    (r"scratch|abras|gouge|scuff", "scratch"),
    (r"paint|peel|chip|coating|lightning|burn", "paint_damage"),
]


def normalise_class(name):
    n = name.lower().replace("_", " ").replace("-", " ")
    for pat, cat in _ALIASES:
        if re.search(pat, n):
            return cat
    return "other"


class DefectDetector:
    def __init__(self, weights=None, conf=0.40, iou=0.5, device=None):
        self.weights = weights or os.environ.get("AEROINSPECT_WEIGHTS", DEFAULT_WEIGHTS)
        if not os.path.exists(self.weights):
            raise FileNotFoundError(
                f"YOLO weights not found: {self.weights}\n"
                "Train them first:  python3 tools/train_yolo.py --data <roboflow export>/data.yaml")
        from ultralytics import YOLO
        self.model = YOLO(self.weights)
        self.names = self.model.names
        self.conf, self.iou, self.device = conf, iou, device
        card = os.path.splitext(self.weights)[0] + "_model_card.json"
        self.card = None
        if os.path.exists(card):
            import json
            with open(card) as f:
                self.card = json.load(f)

    def _predict(self, img, conf):
        h, w = img.shape[:2]
        imgsz = int(min(1280, max(640, 32 * round(max(h, w) / 32))))
        kw = dict(conf=conf, iou=self.iou, imgsz=imgsz, verbose=False)
        if self.device is not None:
            kw["device"] = self.device
        r = self.model.predict(img, **kw)[0]
        out = []
        for b, c, k in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(), r.boxes.cls.cpu().numpy()):
            raw = self.names[int(k)]
            out.append(dict(cls=normalise_class(raw), raw_cls=raw, conf=float(c),
                            box=[float(v) for v in b]))
        return out

    def detect(self, img_bgr, conf=None, tile=1280, overlap=0.2):
        """[{cls, raw_cls, conf, box:[x0,y0,x1,y1]}] on a BGR image."""
        conf = self.conf if conf is None else conf
        h, w = img_bgr.shape[:2]
        if max(h, w) <= 1600:
            return self._predict(img_bgr, conf)
        step = int(tile * (1 - overlap))
        dets = []
        for y in range(0, max(1, h - int(tile * overlap)), step):
            for x in range(0, max(1, w - int(tile * overlap)), step):
                crop = img_bgr[y:y + tile, x:x + tile]
                for d in self._predict(crop, conf):
                    b = d["box"]
                    d["box"] = [b[0] + x, b[1] + y, b[2] + x, b[3] + y]
                    dets.append(d)
        return nms(dets, self.iou)


def nms(dets, iou_thr=0.5):
    """Class-wise non-maximum suppression (for merged tiles)."""
    keep = []
    for cls in {d["cls"] for d in dets}:
        ds = sorted([d for d in dets if d["cls"] == cls], key=lambda d: -d["conf"])
        while ds:
            best = ds.pop(0)
            keep.append(best)
            ds = [d for d in ds if box_iou(best["box"], d["box"]) < iou_thr]
    return keep


def box_iou(a, b):
    x0, y0 = max(a[0], b[0]), max(a[1], b[1])
    x1, y1 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x1 - x0) * max(0.0, y1 - y0)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


__all__ = ["DefectDetector", "CATEGORIES", "LABELS", "normalise_class", "nms", "box_iou", "np"]
