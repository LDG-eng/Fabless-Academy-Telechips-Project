from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye")
POSE_MODEL = "yolov8n-pose.onnx"
EYE_MODEL = "eye_mobilev2_static.onnx"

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

def softmax(x):
    e = np.exp(x - np.max(x))
    return e / e.sum()

def preprocess(crop, mode="m1_1", center_crop=False, to_gray=False):
    img = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
    if to_gray:
        g = cv2.cvtColor(img, cv2.COLOR_RGB2GRAY)
        img = np.stack([g, g, g], axis=-1)
    if center_crop:
        img = cv2.resize(img, (256, 256), interpolation=cv2.INTER_LINEAR)
        img = img[16:240, 16:240]
    else:
        img = cv2.resize(img, (224, 224), interpolation=cv2.INTER_LINEAR)
    img = img.astype(np.float32) / 255.0
    if mode == "m1_1":
        img = (img - 0.5) / 0.5
    elif mode == "imagenet":
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        img = (img - mean) / std
    return np.transpose(img, (2, 0, 1))[None, ...]

# 1) Pose 1회 추론으로 눈 좌표 캐싱
exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp")
img_paths = sorted([p for ext in exts for p in SRC_DIR.rglob(ext)])
pose_sess = ort.InferenceSession(POSE_MODEL, providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

cached = []
for p in img_paths:
    img = cv2.imread(str(p))
    if img is None:
        continue
    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    blob = np.transpose(blob, (2, 0, 1))[None, ...]
    out = pose_sess.run(None, {pose_inp.name: blob})[0][0]
    if out.shape[0] == 56:
        out = out.T
    best = out[int(np.argmax(out[:, 4]))]
    if best[4] < 0.25:
        continue
    kpts = best[5:].reshape(17, 3)
    le = ((kpts[1, 0] - left) / r, (kpts[1, 1] - top) / r, kpts[1, 2])
    re = ((kpts[2, 0] - left) / r, (kpts[2, 1] - top) / r, kpts[2, 2])
    iod = float(np.hypot(le[0] - re[0], le[1] - re[1]))
    cached.append((p.name, img, le, re, iod))

# 2) 크롭 확인용 4x4 격자 이미지 저장 (HALF_SCALE=0.35 기준)
tiles = []
step = max(1, len(cached) // 16)
for name, img, le, re, iod in cached[::step][:16]:
    H, W = img.shape[:2]
    half = max(16, int(iod * 0.35))
    x1, y1 = max(0, int(le[0] - half)), max(0, int(le[1] - half))
    x2, y2 = min(W, int(le[0] + half)), min(H, int(le[1] + half))
    tile = cv2.resize(img[y1:y2, x1:x2], (140, 140))
    cv2.putText(tile, name[:11], (4, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1)
    tiles.append(tile)
while len(tiles) < 16:
    tiles.append(np.zeros((140, 140, 3), dtype=np.uint8))
grid = np.vstack([np.hstack(tiles[i:i+4]) for i in range(0, 16, 4)])
cv2.imwrite("debug_crops_grid.jpg", grid)
print("Saved: debug_crops_grid.jpg (크롭 상태 확인용)")

# 3) 조건별 스윕 테스트
eye_sess = ort.InferenceSession(EYE_MODEL, providers=["CPUExecutionProvider"])
eye_inp = eye_sess.get_inputs()[0].name

configs = [
    ("scale=0.20 [-1,1]",        0.20, "m1_1",     False, False),
    ("scale=0.28 [-1,1]",        0.28, "m1_1",     False, False),
    ("scale=0.35 [-1,1] (현재)", 0.35, "m1_1",     False, False),
    ("scale=0.45 [-1,1]",        0.45, "m1_1",     False, False),
    ("scale=0.35 256->224 CC",   0.35, "m1_1",     True,  False),
    ("scale=0.35 [0,1]",         0.35, "0_1",      False, False),
    ("scale=0.35 ImageNet norm", 0.35, "imagenet", False, False),
    ("scale=0.35 Gray->RGB",     0.35, "m1_1",     False, True),
    ("전체 원본 (크롭없음)",      None, "m1_1",     False, False),
]

print(f"\n{'설정':<25} | {'idx0수':>5} | {'idx1수':>5} | {'min':>5} | {'max':>5} | {'std':>5}")
print("-" * 70)

best_cfg = None
best_std = -1.0
best_records = []

for label, scale, mode, cc, gray in configs:
    probs0 = []
    records = []
    for name, img, le, re, iod in cached:
        H, W = img.shape[:2]
        if scale is None:
            crops = [("FULL", img)]
        else:
            half = max(12, int(iod * scale))
            crops = []
            for side, pt in [("L", le), ("R", re)]:
                if pt[2] > 0.3:
                    x1, y1 = max(0, int(pt[0] - half)), max(0, int(pt[1] - half))
                    x2, y2 = min(W, int(pt[0] + half)), min(H, int(pt[1] + half))
                    c = img[y1:y2, x1:x2]
                    if c.size > 0:
                        crops.append((side, c))
        for side, c in crops:
            inp = preprocess(c, mode=mode, center_crop=cc, to_gray=gray)
            p0 = float(softmax(eye_sess.run(None, {eye_inp: inp})[0][0])[0])
            probs0.append(p0)
            records.append((p0, f"{name}_{side}"))

    arr = np.array(probs0)
    c0 = int(np.sum(arr >= 0.5))
    c1 = int(np.sum(arr < 0.5))
    s = float(np.std(arr))
    print(f"{label:<25} | {c0:5d} | {c1:5d} | {arr.min():5.3f} | {arr.max():5.3f} | {s:5.3f}")
    if s > best_std:
        best_std = s
        best_cfg = label
        best_records = sorted(records)

print("-" * 70)
print(f"가장 분리도가 큰 설정: {best_cfg} (std={best_std:.3f})")
print("  idx0 최저 5개:", [(n, round(p, 3)) for p, n in best_records[:5]])
print("  idx0 최고 5개:", [(n, round(p, 3)) for p, n in best_records[-5:]])
