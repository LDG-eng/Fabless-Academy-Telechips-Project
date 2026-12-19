import re
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye")
OUT_DIR = Path("calib_mideye_16")
OUT_DIR.mkdir(parents=True, exist_ok=True)

def get_num(p: Path):
    nums = re.findall(r"\d+", p.stem)
    return int(nums[-1]) if nums else -1

def letterbox(img, size=(640, 640)):
    h, w = img.shape[:2]
    r = min(size[0] / h, size[1] / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    dw, dh = (size[1] - nw) / 2.0, (size[0] - nh) / 2.0
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    padded = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114))
    return padded, r, left, top

pose_sess = ort.InferenceSession("yolov8n-pose.onnx", providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.JPG", "*.PNG")
img_paths = sorted([p for ext in exts for p in SRC_DIR.rglob(ext)], key=lambda p: (get_num(p), p.name))

saved = 0
for idx, p in enumerate(img_paths, start=1):
    num = get_num(p)
    if num == -1:
        num = idx
    if not (1 <= num <= 49):
        continue

    img = cv2.imread(str(p))
    if img is None:
        continue
    H, W = img.shape[:2]

    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = np.transpose(cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
    out = pose_sess.run(None, {pose_inp.name: blob})[0][0]
    if out.shape[0] == 56:
        out = out.T
    best = out[int(np.argmax(out[:, 4]))]
    kpts = best[5:].reshape(17, 3)

    lx, ly = (kpts[1, 0] - left) / r, (kpts[1, 1] - top) / r
    rx, ry = (kpts[2, 0] - left) / r, (kpts[2, 1] - top) / r
    cx, cy = (lx + rx) * 0.5, (ly + ry) * 0.5
    iod = float(np.hypot(lx - rx, ly - ry))
    half = max(32, int(iod * 1.6))

    x1, y1 = max(0, int(cx - half)), max(0, int(cy - half))
    x2, y2 = min(W, int(cx + half)), min(H, int(cy + half))
    crop_224 = cv2.resize(img[y1:y2, x1:x2], (224, 224), interpolation=cv2.INTER_LINEAR)

    tag = "open" if num <= 30 else "closed"
    cv2.imwrite(str(OUT_DIR / f"{num:02d}_{tag}.jpg"), crop_224)
    saved += 1

print(f"Saved {saved} images (224x224) to {OUT_DIR.resolve()}")
