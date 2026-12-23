# Train the defect detector on Google Colab (copy-paste version)

No notebook file is needed. Open https://colab.research.google.com, click **New notebook**, then
**Runtime → Change runtime type → T4 GPU → Save**.

Paste each block below into its own cell (**+ Code**) and run the cells in order with the ▶ button.

(Alternative: in Colab, **File → Upload notebook** and choose `tools/train_on_colab.ipynb` from the project.)

---

### Cell 1: upload the project zip and install

```python
from google.colab import files
up = files.upload()                      # choose a320_uav_inspection_gazebo.zip
!unzip -q -o a320_uav_inspection_gazebo.zip
%cd a320_uav_inspection_gazebo
!pip -q install ultralytics roboflow
!nvidia-smi -L
```

### Cell 2: get the dataset (use ONE of the two options)

**Option A: with the Roboflow API key** (Roboflow → Settings → API Keys; the workspace name is in the
URL `app.roboflow.com/<workspace>/...`)

```python
import os
os.environ["ROBOFLOW_API_KEY"] = "PASTE_YOUR_KEY_HERE"
WORKSPACE = "PASTE_WORKSPACE_HERE"
DATA_ARGS = f"--roboflow {WORKSPACE}/aircraft-defects-8plvs/2"
```

**Option B: with the zip from the Roboflow website** (Download Dataset → format **YOLOv8** → download zip)

```python
from google.colab import files
up = files.upload()                      # the Roboflow YOLOv8 zip
!mkdir -p datasets/roboflow && unzip -q -o "{list(up)[0]}" -d datasets/roboflow
DATA_ARGS = "--data datasets/roboflow"
```

### Cell 3: train (about 1 hour; stops early when it no longer improves)

```python
!python tools/train_yolo.py {DATA_ARGS} --model yolov8s.pt --epochs 100 --imgsz 1024 --batch 8 --device 0 --patience 25
```

### Cell 4: show the accuracy and download the model

```python
import json
card = json.load(open("aeroinspect/models/defects_model_card.json"))
print("mAP50 %.3f  precision %.3f  recall %.3f" % (card["mAP50"], card["precision"], card["recall"]))
print("per class:", {k: round(v, 3) for k, v in card["per_class_AP50"].items()})
from google.colab import files
files.download("aeroinspect/models/defects.pt")
files.download("aeroinspect/models/defects_model_card.json")
```

### After training

Copy the two downloaded files, `defects.pt` and `defects_model_card.json`, into the project folder
`aeroinspect/models/`, replacing the old ones. The app (`python3 -m aeroinspect.app`), the drone mission
and the Word report then use the new model automatically. The report shows the new accuracy figures.

**If something goes wrong**
- `CUDA` / `device 0` error: the GPU runtime is not on. Go to Runtime → Change runtime type → T4 GPU, then run again from Cell 1.
- Out of memory: in Cell 3 change `--batch 8` to `--batch 4`.
- Colab disconnects after a long time: run Cell 3 again; it starts from the beginning but is fast on the GPU.
