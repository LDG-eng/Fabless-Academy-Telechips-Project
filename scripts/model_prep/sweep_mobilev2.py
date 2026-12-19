import re
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye")
POSE_MODEL = "yolov8n-pose.onnx"
EYE_MODEL = "eye_mobilev2_static.onnx"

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

def prep(bgr, mode="rgb_m11", hf_crop=False):
    img = bgr if mode.startswith("bgr") else cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    if hf_crop:
        h, w = img.shape[:2]
        s = 256.0 / min(h, w)
        nw, nh = max(224, int(round(w * s))), max(224, int(round(h * s)))
        img = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR)
        y0, x0 = (nh - 224) // 2, (nw - 224) // 2
        img = img[y0:y0 + 224, x0:x0 + 224]
    else:
        img = cv2.resize(img, (224, 224), interpolation=cv2.INTER_LINEAR)

    x = img.astype(np.float32) / 255.0
    if mode.endswith("m11"):
        x = (x - 0.5) / 0.5
    elif mode.endswith("imnet"):
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        x = (x - mean) / std
    return np.transpose(x, (2, 0, 1))[None, ...]

exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.JPG", "*.PNG")
img_paths = sorted([p for ext in exts for p in SRC_DIR.rglob(ext)], key=lambda p: (get_num(p), p.name))

pose_sess = ort.InferenceSession(POSE_MODEL, providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

eye_sess = ort.InferenceSession(EYE_MODEL, providers=["CPUExecutionProvider"])
eye_inp_name = eye_sess.get_inputs()[0].name

# 1) Pose 키포인트 1회만 추출해 캐싱
samples = []
for idx, p in enumerate(img_paths, start=1):
    num = get_num(p)
    if num == -1:
        num = idx
    if 1 <= num <= 30:
        gt = 1
    elif 31 <= num <= 49:
        gt = 0
    else:
        continue

    img = cv2.imread(str(p))
    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = np.transpose(cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
    out = pose_sess.run(None, {pose_inp.name: blob})[0][0]
    if out.shape[0] == 56:
        out = out.T
    best = out[int(np.argmax(out[:, 4]))]
    kpts = best[5:].reshape(17, 3)
    head = [((kpts[k, 0] - left) / r, (kpts[k, 1] - top) / r, kpts[k, 2]) for k in range(5)]
    iod = float(np.hypot(head[1][0] - head[2][0], head[1][1] - head[2][1]))
    samples.append((num, gt, img, head, iod))

print(f"Loaded {len(samples)} samples (Open={sum(s[1]==1 for s in samples)}, Closed={sum(s[1]==0 for s in samples)})\n")

configs = [
    ("nose   x1.8 HF",       "nose",    1.8, True,  "rgb_m11"),
    ("mideye x1.0 direct",   "mideye",  1.0, False, "rgb_m11"),
    ("mideye x1.3 direct",   "mideye",  1.3, False, "rgb_m11"),
    ("mideye x1.6 direct",   "mideye",  1.6, False, "rgb_m11"),
    ("mideye x2.0 direct",   "mideye",  2.0, False, "rgb_m11"),
    ("mideye x2.5 direct",   "mideye",  2.5, False, "rgb_m11"),
    ("nose   x1.3 direct",   "nose",    1.3, False, "rgb_m11"),
    ("nose   x1.6 direct",   "nose",    1.6, False, "rgb_m11"),
    ("nose   x2.2 direct",   "nose",    2.2, False, "rgb_m11"),
    ("mideye x1.6 BGR",      "mideye",  1.6, False, "bgr_m11"),
    ("mideye x1.6 [0,1]",    "mideye",  1.6, False, "rgb_01"),
    ("mideye x1.6 ImageNet", "mideye",  1.6, False, "rgb_imnet"),
]

print(f"{'설정':<22} | {'Acc@0.5':>7} | {'BestAcc(thr)':>14} | {'Open중앙':>8} | {'Open하위10%':>10} | {'Closed최대':>10} | {'로짓갭':>6}")
print("-" * 92)

for name, center, scale, hf_crop, mode in configs:
    open_p, closed_p = [], []
    open_d, closed_d = [], []
    all_items = []

    for num, gt, img, head, iod in samples:
        H, W = img.shape[:2]
        if center == "mideye":
            cx = (head[1][0] + head[2][0]) * 0.5
            cy = (head[1][1] + head[2][1]) * 0.5
        else:
            cx, cy = head[0][0], head[0][1]

        half = max(32, int(iod * scale))
        x1, y1 = max(0, int(cx - half)), max(0, int(cy - half))
        x2, y2 = min(W, int(cx + half)), min(H, int(cy + half))
        crop = img[y1:y2, x1:x2]

        logits = eye_sess.run(None, {eye_inp_name: prep(crop, mode=mode, hf_crop=hf_crop)})[0][0]
        diff = float(logits[1] - logits[0])  # 양수면 Open, 음수면 Closed
        p_open = float(1.0 / (1.0 + np.exp(-diff)))

        all_items.append((num, gt, p_open, diff))
        if gt == 1:
            open_p.append(p_open)
            open_d.append(diff)
        else:
            closed_p.append(p_open)
            closed_d.append(diff)

    acc_05 = sum((1 if p >= 0.5 else 0) == gt for _, gt, p, _ in all_items) / len(all_items) * 100
    best_acc, best_thr = 0.0, 0.5
    for thr in np.linspace(0.01, 0.95, 189):
        acc = sum((1 if p >= thr else 0) == gt for _, gt, p, _ in all_items) / len(all_items) * 100
        if acc > best_acc:
            best_acc, best_thr = acc, thr

    logit_gap = float(np.percentile(open_d, 10) - np.max(closed_d))
    print(f"{name:<22} | {acc_05:6.1f}% | {best_acc:5.1f}%({best_thr:4.2f}) | {np.median(open_p):8.3f} | {np.percentile(open_p, 10):10.3f} | {np.max(closed_p):10.3f} | {logit_gap:+6.2f}")
