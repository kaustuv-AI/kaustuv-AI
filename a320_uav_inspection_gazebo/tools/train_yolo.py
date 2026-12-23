#!/usr/bin/env python3
"""Train / fine-tune the YOLOv8 defect detector.

Real data (recommended) - the Roboflow aircraft defect dataset:
  a) Roboflow web: Download Dataset -> format "YOLOv8" -> unzip, then
        python3 tools/train_yolo.py --data path/to/unzipped/data.yaml
  b) or let this script download it (needs internet + your API key):
        export ROBOFLOW_API_KEY=xxxx
        python3 tools/train_yolo.py --roboflow WORKSPACE/PROJECT/VERSION

Synthetic data (pipeline test only):
        python3 tools/make_synthetic_dataset.py --out datasets/synthetic_defects
        python3 tools/train_yolo.py --data datasets/synthetic_defects/data.yaml

The best weights are copied to aeroinspect/models/defects.pt (used by the app
and by the on-board inspector), plus a model_card.json with the metrics.
"""
import argparse
import json
import os
import shutil
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def download_roboflow(spec, out_dir):
    try:
        from roboflow import Roboflow
    except ImportError:
        sys.exit("pip install roboflow   (or download the YOLOv8 zip from the Roboflow website)")
    key = os.environ.get("ROBOFLOW_API_KEY")
    if not key:
        sys.exit("set ROBOFLOW_API_KEY (Roboflow -> Settings -> API Keys)")
    ws, proj, ver = spec.split("/")
    ds = Roboflow(api_key=key).workspace(ws).project(proj).version(int(ver)).download(
        "yolov8", location=out_dir)
    return os.path.join(ds.location, "data.yaml")


def prepare_data_yaml(path):
    """Accept a data.yaml or the folder of an unzipped Roboflow export, and repair
    the split paths: Roboflow writes "../train/images", which only works from one
    particular working directory. Writes data_fixed.yaml next to the original."""
    import glob
    import yaml
    if os.path.isdir(path):
        found = sorted(glob.glob(os.path.join(path, "**", "data.yaml"), recursive=True), key=len)
        if not found:
            sys.exit(f"no data.yaml under {path}")
        path = found[0]
    base = os.path.dirname(os.path.abspath(path))
    with open(path) as f:
        d = yaml.safe_load(f)
    for split in ("train", "val", "test"):
        v = d.get(split)
        if not isinstance(v, str):
            continue
        for cand in (v, os.path.join(base, v), os.path.join(base, v.replace("../", "", 1)),
                     os.path.join(base, v.lstrip("./"))):
            if os.path.isdir(cand):
                d[split] = os.path.abspath(cand)
                break
        else:
            if split != "test":
                sys.exit(f"{split} images not found: {v} (relative to {base})")
            d.pop(split)
    d.pop("path", None)
    out = os.path.join(base, "data_fixed.yaml")
    with open(out, "w") as f:
        yaml.safe_dump(d, f, sort_keys=False)
    print(f"dataset: {out}  classes: {d.get('names')}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", help="data.yaml of a YOLOv8 dataset")
    ap.add_argument("--roboflow", help="WORKSPACE/PROJECT/VERSION to download")
    ap.add_argument("--model", default="yolov8n.pt", help="start weights (yolov8n/s/m.pt or a .pt to fine-tune)")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--batch", type=int, default=16)
    ap.add_argument("--device", default=None, help="0 for GPU, cpu for CPU (auto if omitted)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--name", default="defects")
    ap.add_argument("--patience", type=int, default=20)
    ap.add_argument("--out", default=os.path.join(ROOT, "aeroinspect", "models", "defects.pt"))
    ap.add_argument("--finalize", action="store_true",
                    help="only export runs/<name>/weights/best.pt (e.g. after stopping training early)")
    a = ap.parse_args()

    if a.finalize:
        # export the best weights of an earlier / interrupted run
        return finalize(os.path.join(ROOT, "runs", a.name, "weights", "best.pt"), a, time.time())
    if a.roboflow:
        a.data = download_roboflow(a.roboflow, os.path.join(ROOT, "datasets", a.roboflow.replace("/", "_")))
    if not a.data:
        sys.exit("give --data or --roboflow")
    a.data_original = a.data
    a.data = prepare_data_yaml(a.data)

    from ultralytics import YOLO
    t0 = time.time()
    model = YOLO(a.model)
    kw = dict(data=a.data, epochs=a.epochs, imgsz=a.imgsz, batch=a.batch, workers=a.workers,
              project=os.path.join(ROOT, "runs"), name=a.name, exist_ok=True,
              patience=a.patience, plots=True, verbose=False)
    if a.device is not None:
        kw["device"] = a.device
    model.train(**kw)
    finalize(os.path.join(ROOT, "runs", a.name, "weights", "best.pt"), a, t0)


def _epochs_done(best):
    fn = os.path.join(os.path.dirname(os.path.dirname(best)), "results.csv")
    if not os.path.exists(fn):
        return None
    with open(fn) as f:
        return max(0, sum(1 for _ in f) - 1)


def finalize(best, a, t0):
    from ultralytics import YOLO
    metrics = YOLO(best).val(data=a.data, split="val", imgsz=a.imgsz, verbose=False,
                             project=os.path.join(ROOT, "runs"), name=a.name + "_val", exist_ok=True)
    names = metrics.names
    card = {
        "weights": os.path.relpath(a.out, ROOT),
        "trained_on": a.roboflow or os.path.relpath(os.path.abspath(getattr(a, "data_original", a.data)), ROOT),
        "start_weights": a.model,
        "epochs_trained": _epochs_done(best), "imgsz": a.imgsz,
        "classes": [names[i] for i in sorted(names)],
        "mAP50": float(metrics.box.map50), "mAP50_95": float(metrics.box.map),
        "precision": float(metrics.box.mp), "recall": float(metrics.box.mr),
        "per_class_AP50": {names[int(c)]: float(v) for c, v in zip(metrics.box.ap_class_index, metrics.box.ap50)},
        "created": time.strftime("%Y-%m-%d %H:%M"),
    }
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    shutil.copy(best, a.out)
    from ultralytics.utils.torch_utils import strip_optimizer
    strip_optimizer(a.out)                     # deployable weights only (~6 MB for YOLOv8n)
    with open(os.path.splitext(a.out)[0] + "_model_card.json", "w") as f:
        json.dump(card, f, indent=2)
    print(json.dumps(card, indent=2))


if __name__ == "__main__":
    main()
