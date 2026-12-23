"""Procedural aircraft-skin defect images (crack, dent, corrosion, missing fastener).

Two uses:
  1. a synthetic YOLOv8 dataset (same folder layout as a Roboflow "YOLOv8"
     export) to test the whole pipeline before the real Roboflow data is
     available, and to pre-train / augment it;
  2. defect texture panels that are glued onto the Gazebo A320, so that a
     simulated inspection flight photographs defects whose true position on
     the aircraft is known (ground truth for the localisation accuracy check).

Synthetic images are NOT a substitute for real defect photos: a model trained
only on them must never be used to sign off a real aircraft. Train on the
Roboflow aircraft-defect dataset (tools/train_yolo.py) for field use.
"""
import math
import os

import cv2
import numpy as np

CLASSES = ["crack", "dent", "corrosion", "missing_fastener"]

# Paint colours (BGR) of the parts of the simulated aircraft
SKIN_COLOURS = {
    "white": (238, 238, 236),
    "grey": (196, 192, 186),
    "blue": (140, 52, 22),
    "metal": (190, 190, 192),
}


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def _smooth_noise(h, w, scale, rng):
    """Low-frequency noise in [0, 1] (value noise upsampled with cubic interp)."""
    gh, gw = max(2, int(h / scale) + 2), max(2, int(w / scale) + 2)
    g = rng.random((gh, gw)).astype(np.float32)
    return cv2.resize(g, (w, h), interpolation=cv2.INTER_CUBIC).clip(0, 1)


def _clip_box(box, w, h):
    x0, y0, x1, y1 = box
    return (max(0, int(x0)), max(0, int(y0)), min(w - 1, int(x1)), min(h - 1, int(y1)))


# ---------------------------------------------------------------------------
# skin
# ---------------------------------------------------------------------------
def skin(h, w, rng, colour=None, rivet_px=None, panel_px=None):
    """Painted aluminium skin with panel seams and rivet rows.

    Returns (image BGR uint8, rivets [(x, y, r)])."""
    colour = colour or SKIN_COLOURS[rng.choice(list(SKIN_COLOURS))]
    base = np.ones((h, w, 3), np.float32) * np.array(colour, np.float32)
    # lighting gradient + low-frequency paint mottling + sensor-ish noise
    gx = np.linspace(rng.uniform(-1, 1), rng.uniform(-1, 1), w, dtype=np.float32)
    gy = np.linspace(rng.uniform(-1, 1), rng.uniform(-1, 1), h, dtype=np.float32)
    grad = 1.0 + 0.10 * (gy[:, None] + gx[None, :]) / 2
    mott = 1.0 + 0.05 * (_smooth_noise(h, w, rng.uniform(40, 160), rng) - 0.5)
    img = base * (grad * mott)[..., None]
    img += rng.normal(0, 2.0, img.shape).astype(np.float32)

    rivet_px = rivet_px or float(rng.uniform(3.0, 7.0))
    panel_px = panel_px or float(rng.uniform(140, 320))
    rivets = []
    # panel seams (dark thin lines) with rivet rows either side
    angle = rng.uniform(-0.25, 0.25)
    ca, sa = math.cos(angle), math.sin(angle)
    off_x = rng.uniform(0, panel_px)
    off_y = rng.uniform(0, panel_px * 0.7)
    seam_col = tuple(float(c) * 0.55 for c in base[0, 0])
    pitch = rivet_px * rng.uniform(4.0, 6.0)
    diag = int(math.hypot(w, h)) + 2
    for k in range(-4, int(diag / panel_px) + 5):
        # vertical-ish seams
        u = off_x + k * panel_px
        p0 = (u * ca - (-diag) * sa, u * sa + (-diag) * ca)
        p1 = (u * ca - diag * sa, u * sa + diag * ca)
        cv2.line(img, tuple(map(int, p0)), tuple(map(int, p1)), seam_col, 1, cv2.LINE_AA)
        for side in (-1, 1):
            uu = u + side * rivet_px * 2.2
            for t in np.arange(-diag, diag, pitch):
                x, y = uu * ca - t * sa, uu * sa + t * ca
                if 0 <= x < w and 0 <= y < h:
                    rivets.append((x, y, rivet_px / 2))
        # horizontal-ish seams (fewer)
        v = off_y + k * panel_px * 0.7
        q0 = (-diag * ca - v * sa, -diag * sa + v * ca)
        q1 = (diag * ca - v * sa, diag * sa + v * ca)
        cv2.line(img, tuple(map(int, q0)), tuple(map(int, q1)), seam_col, 1, cv2.LINE_AA)
    for (x, y, r) in rivets:
        _draw_rivet(img, x, y, r)
    return img.clip(0, 255).astype(np.uint8), rivets


def _draw_rivet(img, x, y, r):
    c = img[int(y), int(x)].astype(np.float32)
    cv2.circle(img, (int(round(x)), int(round(y))), max(1, int(round(r))),
               tuple(float(v) * 0.80 for v in c), -1, cv2.LINE_AA)
    cv2.circle(img, (int(round(x - r * 0.3)), int(round(y - r * 0.3))), max(1, int(r * 0.45)),
               tuple(min(255.0, float(v) * 1.08) for v in c), -1, cv2.LINE_AA)


# ---------------------------------------------------------------------------
# defects - each draws in place and returns its bounding box (x0, y0, x1, y1)
# ---------------------------------------------------------------------------
def draw_crack(img, rng, start=None, length=None, width=None):
    h, w = img.shape[:2]
    length = length or rng.uniform(0.12, 0.45) * min(h, w)
    width = width or rng.uniform(1.0, 2.6)
    x, y = start if start is not None else (rng.uniform(0.2, 0.8) * w, rng.uniform(0.2, 0.8) * h)
    heading = rng.uniform(0, 2 * math.pi)
    pts = [(x, y)]
    seg = max(3.0, length / 25)
    for _ in range(int(length / seg)):
        heading += rng.normal(0, 0.35)
        x += seg * math.cos(heading)
        y += seg * math.sin(heading)
        pts.append((x, y))
    allpts = list(pts)
    # a couple of short branches
    for _ in range(rng.integers(0, 3)):
        i = rng.integers(1, len(pts))
        bx, by = pts[i]
        bh = heading + rng.choice([-1, 1]) * rng.uniform(0.5, 1.2)
        br = [(bx, by)]
        for _ in range(rng.integers(3, 8)):
            bh += rng.normal(0, 0.4)
            bx += seg * 0.8 * math.cos(bh)
            by += seg * 0.8 * math.sin(bh)
            br.append((bx, by))
        cv2.polylines(img, [np.array(br, np.int32)], False, (40, 40, 45),
                      max(1, int(width * 0.6)), cv2.LINE_AA)
        allpts += br
    col = tuple(int(v) for v in rng.uniform(25, 60, 3))
    # light edge (raised paint) then the dark fissure
    cv2.polylines(img, [np.array(pts, np.int32)], False,
                  (225, 225, 225), max(1, int(width + 1.5)), cv2.LINE_AA)
    cv2.polylines(img, [np.array(pts, np.int32)], False, col, max(1, int(round(width))), cv2.LINE_AA)
    a = np.array(allpts)
    pad = 4 + width
    return _clip_box((a[:, 0].min() - pad, a[:, 1].min() - pad,
                      a[:, 0].max() + pad, a[:, 1].max() + pad), w, h)


def draw_dent(img, rng, centre=None, radius=None):
    h, w = img.shape[:2]
    r = radius or rng.uniform(0.05, 0.16) * min(h, w)
    cx, cy = centre if centre is not None else (rng.uniform(r, w - r), rng.uniform(r, h - r))
    ax = r * rng.uniform(0.7, 1.3)
    ang = rng.uniform(0, math.pi)
    depth = rng.uniform(0.5, 1.0)
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    dx, dy = xx - cx, yy - cy
    u = (dx * math.cos(ang) + dy * math.sin(ang)) / ax
    v = (-dx * math.sin(ang) + dy * math.cos(ang)) / r
    hgt = -depth * np.exp(-(u ** 2 + v ** 2) * 2.0)
    gy, gx = np.gradient(hgt)
    light = np.array([rng.uniform(-1, 1), rng.uniform(-1, 1), 1.0])
    light /= np.linalg.norm(light)
    k = r * rng.uniform(0.25, 0.45)
    n = np.dstack([-gx * k, -gy * k, np.ones_like(gx)])
    n /= np.linalg.norm(n, axis=2, keepdims=True)
    shade = np.clip((n @ light) / light[2], 0.55, 1.3)
    spec = np.clip(shade - 1.08, 0, None) * 1.5
    img[:] = np.clip(img.astype(np.float32) * shade[..., None] + 255 * spec[..., None], 0, 255).astype(np.uint8)
    ext = 1.25
    ex = math.sqrt((ax * math.cos(ang)) ** 2 + (r * math.sin(ang)) ** 2) * ext
    ey = math.sqrt((ax * math.sin(ang)) ** 2 + (r * math.cos(ang)) ** 2) * ext
    return _clip_box((cx - ex, cy - ey, cx + ex, cy + ey), w, h)


def draw_corrosion(img, rng, centre=None, radius=None):
    h, w = img.shape[:2]
    r = radius or rng.uniform(0.05, 0.18) * min(h, w)
    cx, cy = centre if centre is not None else (rng.uniform(r, w - r), rng.uniform(r, h - r))
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
    d = np.sqrt(((xx - cx) / (r * rng.uniform(0.7, 1.4))) ** 2 + ((yy - cy) / r) ** 2)
    noise = _smooth_noise(h, w, max(4.0, r / 3), rng)
    edge = _smooth_noise(h, w, max(2.0, r / 12), rng)
    mask = (noise * 0.8 + (1 - d) * 0.9 + (edge - 0.5) * 0.35) > 0.85
    fine = _smooth_noise(h, w, 3.0, rng)
    rust = np.stack([
        25 + 40 * fine,                # B
        60 + 70 * fine,                # G
        110 + 90 * fine,               # R
    ], axis=2)
    alpha = cv2.GaussianBlur(mask.astype(np.float32), (0, 0), 1.2)[..., None] * 0.92
    out = img.astype(np.float32) * (1 - alpha) + rust * alpha
    # blistered paint ring
    ring = cv2.dilate(mask.astype(np.uint8), np.ones((5, 5), np.uint8)) - mask.astype(np.uint8)
    out[ring > 0] = out[ring > 0] * 0.8
    img[:] = out.clip(0, 255).astype(np.uint8)
    ys, xs = np.nonzero(mask)
    if len(xs) == 0:
        return None
    return _clip_box((xs.min() - 2, ys.min() - 2, xs.max() + 2, ys.max() + 2), w, h)


def draw_missing_fastener(img, rng, rivets, min_px=10):
    """Turn one rivet into an empty, stained fastener hole."""
    h, w = img.shape[:2]
    cand = [rv for rv in rivets if 2 * rv[2] < w and 8 < rv[0] < w - 8 and 8 < rv[1] < h - 8]
    if not cand:
        return None
    x, y, r = cand[rng.integers(len(cand))]
    r = max(r, 2.0)
    c = img[int(y), int(x)].astype(float)
    cv2.circle(img, (int(x), int(y)), int(round(r * 1.25)), tuple(v * 0.65 for v in c), -1, cv2.LINE_AA)
    cv2.circle(img, (int(x), int(y)), max(1, int(round(r * 0.75))), (18, 18, 20), -1, cv2.LINE_AA)
    # streak of dirt downstream of the hole
    L = r * rng.uniform(3, 7)
    a = rng.uniform(0, 2 * math.pi)
    cv2.line(img, (int(x), int(y)), (int(x + L * math.cos(a)), int(y + L * math.sin(a))),
             tuple(v * 0.75 for v in c), max(1, int(r * 0.6)), cv2.LINE_AA)
    half = max(min_px / 2, r * 2.2)
    return _clip_box((x - half, y - half, x + half, y + half), w, h)


DRAWERS = {"crack": draw_crack, "dent": draw_dent, "corrosion": draw_corrosion}


def add_defects(img, rivets, rng, n=None, classes=CLASSES):
    """Add n random defects; returns [(class_id, x0, y0, x1, y1)]."""
    n = n if n is not None else int(rng.integers(1, 5))
    out = []
    for _ in range(n):
        name = classes[rng.integers(len(classes))]
        if name == "missing_fastener":
            box = draw_missing_fastener(img, rng, rivets)
        elif name == "crack" and rivets and rng.random() < 0.6:
            rx, ry, _ = rivets[rng.integers(len(rivets))]
            box = draw_crack(img, rng, start=(rx, ry))      # cracks grow from fastener holes
        else:
            box = DRAWERS[name](img, rng)
        if box is not None and box[2] - box[0] > 4 and box[3] - box[1] > 4:
            out.append((CLASSES.index(name), *box))
    return out


# ---------------------------------------------------------------------------
# camera-like degradation (to look like a drone photo)
# ---------------------------------------------------------------------------
def photo_augment(img, rng):
    img = img.astype(np.float32)
    img = img * rng.uniform(0.6, 1.25) + rng.uniform(-25, 25)          # exposure
    if rng.random() < 0.5:                                              # colour cast
        img *= rng.uniform(0.9, 1.1, 3)
    if rng.random() < 0.4:                                              # hard shadow
        h, w = img.shape[:2]
        pts = rng.uniform(0, 1, (4, 2)) * [w, h]
        m = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(m, cv2.convexHull(pts.astype(np.int32)), 1)
        img[m > 0] *= rng.uniform(0.45, 0.8)
    img = img.clip(0, 255).astype(np.uint8)
    if rng.random() < 0.5:
        k = int(rng.choice([3, 5]))
        img = cv2.GaussianBlur(img, (k, k), 0)
    if rng.random() < 0.2:                                              # motion blur
        k = int(rng.integers(3, 8))
        kern = np.zeros((k, k), np.float32)
        kern[k // 2, :] = 1.0 / k
        img = cv2.filter2D(img, -1, kern)
    noise = rng.normal(0, rng.uniform(1, 6), img.shape)
    img = (img.astype(np.float32) + noise).clip(0, 255).astype(np.uint8)
    q = int(rng.integers(55, 95))
    return cv2.imdecode(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, q])[1], cv2.IMREAD_COLOR)


def _paste_on_background(patch, boxes, bg, rng, size):
    """Warp the skin patch into a random quad of a background photo."""
    bg = cv2.resize(bg, (size, size))
    ph, pw = patch.shape[:2]
    s = rng.uniform(0.45, 0.95) * size
    cx, cy = rng.uniform(s / 2, size - s / 2, 2)
    jitter = rng.uniform(-0.08, 0.08, (4, 2)) * s
    dst = np.float32([[cx - s / 2, cy - s / 2], [cx + s / 2, cy - s / 2],
                      [cx + s / 2, cy + s / 2], [cx - s / 2, cy + s / 2]]) + jitter
    src = np.float32([[0, 0], [pw, 0], [pw, ph], [0, ph]])
    H = cv2.getPerspectiveTransform(src, dst.astype(np.float32))
    warped = cv2.warpPerspective(patch, H, (size, size))
    m = cv2.warpPerspective(np.ones((ph, pw), np.uint8) * 255, H, (size, size))
    out = bg.copy()
    out[m > 0] = warped[m > 0]
    new = []
    for (c, x0, y0, x1, y1) in boxes:
        pts = cv2.perspectiveTransform(np.float32([[[x0, y0]], [[x1, y0]], [[x1, y1]], [[x0, y1]]]), H)[:, 0]
        bx = _clip_box((pts[:, 0].min(), pts[:, 1].min(), pts[:, 0].max(), pts[:, 1].max()), size, size)
        if bx[2] - bx[0] > 4 and bx[3] - bx[1] > 4:
            new.append((c, *bx))
    return out, new


def training_image(rng, size=640, backgrounds=None):
    """One synthetic training image and its boxes [(cls, x0, y0, x1, y1)]."""
    use_bg = backgrounds and rng.random() < 0.35
    ph = pw = size if not use_bg else int(size * rng.uniform(0.6, 1.0))
    img, rivets = skin(ph, pw, rng)
    boxes = add_defects(img, rivets, rng, n=int(rng.integers(0, 5)) if rng.random() < 0.1 else None)
    if use_bg:
        bg = backgrounds[rng.integers(len(backgrounds))]
        img, boxes = _paste_on_background(img, boxes, bg, rng, size)
    if rng.random() < 0.5:
        img = cv2.flip(img, 1)
        boxes = [(c, size - 1 - x1, y0, size - 1 - x0, y1) for (c, x0, y0, x1, y1) in boxes]
    return photo_augment(img, rng), boxes


def write_yolo_label(path, boxes, w, h):
    with open(path, "w") as f:
        for (c, x0, y0, x1, y1) in boxes:
            f.write(f"{c} {(x0 + x1) / 2 / w:.6f} {(y0 + y1) / 2 / h:.6f} "
                    f"{(x1 - x0) / w:.6f} {(y1 - y0) / h:.6f}\n")


def build_dataset(out_dir, n_train=1200, n_valid=200, n_test=100, size=640, seed=0,
                  background_dir=None):
    """Write a dataset with the Roboflow YOLOv8 export layout:
    out_dir/{train,valid,test}/{images,labels}, out_dir/data.yaml"""
    rng = np.random.default_rng(seed)
    backgrounds = []
    if background_dir and os.path.isdir(background_dir):
        for fn in sorted(os.listdir(background_dir)):
            im = cv2.imread(os.path.join(background_dir, fn))
            if im is not None:
                backgrounds.append(im)
    counts = {c: 0 for c in CLASSES}
    for split, n in (("train", n_train), ("valid", n_valid), ("test", n_test)):
        os.makedirs(os.path.join(out_dir, split, "images"), exist_ok=True)
        os.makedirs(os.path.join(out_dir, split, "labels"), exist_ok=True)
        for i in range(n):
            img, boxes = training_image(rng, size, backgrounds)
            stem = f"syn_{split}_{i:05d}"
            cv2.imwrite(os.path.join(out_dir, split, "images", stem + ".jpg"), img,
                        [cv2.IMWRITE_JPEG_QUALITY, 92])
            write_yolo_label(os.path.join(out_dir, split, "labels", stem + ".txt"), boxes, size, size)
            for b in boxes:
                counts[CLASSES[b[0]]] += 1
    with open(os.path.join(out_dir, "data.yaml"), "w") as f:
        f.write(f"path: {os.path.abspath(out_dir)}\ntrain: train/images\nval: valid/images\n"
                f"test: test/images\nnc: {len(CLASSES)}\nnames: {CLASSES}\n")
    return counts


# ---------------------------------------------------------------------------
# texture panels for the Gazebo aircraft (ground truth known)
# ---------------------------------------------------------------------------
def defect_panel(width_m, height_m, px_per_m, colour, defects, seed=0):
    """Skin texture of width_m x height_m with defects at given panel positions.

    defects: [(class_name, u_m, v_m, size_m)] - u to the right, v down, from
    the panel's top-left corner. Returns (image, [(class, x0, y0, x1, y1) px]).
    """
    rng = np.random.default_rng(seed)
    w, h = int(width_m * px_per_m), int(height_m * px_per_m)
    rivet_px = 0.06 * px_per_m
    img, rivets = skin(h, w, rng, colour=colour, rivet_px=rivet_px, panel_px=0.9 * px_per_m)
    boxes = []
    for name, u, v, size in defects:
        cx, cy, s = u * px_per_m, v * px_per_m, size * px_per_m
        if name == "crack":
            b = draw_crack(img, rng, start=(cx - s / 2, cy), length=s, width=max(2.0, 0.012 * px_per_m))
        elif name == "dent":
            b = draw_dent(img, rng, centre=(cx, cy), radius=s / 2)
        elif name == "corrosion":
            b = draw_corrosion(img, rng, centre=(cx, cy), radius=s / 2)
        elif name == "missing_fastener":
            near = sorted(rivets, key=lambda r: (r[0] - cx) ** 2 + (r[1] - cy) ** 2)[:1]
            b = draw_missing_fastener(img, rng, near, min_px=s)
        else:
            raise ValueError(name)
        if b is not None:
            boxes.append((name, *b))
    return img, boxes
