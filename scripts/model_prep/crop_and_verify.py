import os, glob
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye")
OUT_DIR = Path("calib_eyes_cropped")
OUT_DIR.mkdir(parents=True, exist_ok=True)

POSE_MODEL = "yolov8n-pose.onnx"
EYE_MODEL = "eye_mobilev2_static.onnx"
HALF_SCALE = 0.35  # 크롭 정사각형 한 변 = 양쪽 눈 거리(IOD) * 0.70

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

# 1) 이미지 목록 수집 (하위 폴더 포함)
exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.JPG", "*.PNG")
img_paths = sorted([p for ext in exts for p in SRC_DIR.rglob(ext)])
print(f"Found {len(img_paths)} images in {SRC_DIR.resolve()}")
if not img_paths:
    raise SystemExit("이미지를 찾지 못했습니다. calib_eye_crops 경로를 확인하세요.")

pose_sess = ort.InferenceSession(POSE_MODEL, providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

eye_sess = ort.InferenceSession(EYE_MODEL, providers=["CPUExecutionProvider"])
eye_inp_name = eye_sess.get_inputs()[0].name

print(f"Pose input: {pose_inp.name} ({pose_h}x{pose_w})")
print(f"{'파일명':<30} | {'눈':<2} | {'크기':<9} | {'idx0':>6} | {'idx1':>6} | 판정")
print("-" * 78)

saved_cnt = 0
no_det_cnt = 0
idx0_cnt = 0
idx1_cnt = 0

for p in img_paths:
    img = cv2.imread(str(p))
    if img is None:
        continue
    H, W = img.shape[:2]

    # YOLOv8n-pose 전처리
    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
    blob = np.transpose(blob, (2, 0, 1))[None, ...]

    out = pose_sess.run(None, {pose_inp.name: blob})[0][0]
    if out.shape[0] == 56:
        out = out.T  # (8400, 56)

    best_idx = int(np.argmax(out[:, 4]))
    best = out[best_idx]
    if best[4] < 0.25:
        no_det_cnt += 1
        print(f"{p.name:<30} | -- | 사람 미검출 (conf={best[4]:.2f})")
        continue

    kpts = best[5:].reshape(17, 3)
    le_x, le_y, le_c = (kpts[1, 0] - left) / r, (kpts[1, 1] - top) / r, kpts[1, 2]
    re_x, re_y, re_c = (kpts[2, 0] - left) / r, (kpts[2, 1] - top) / r, kpts[2, 2]
    bw = best[2] / r

    if le_c > 0.3 and re_c > 0.3:
        iod = float(np.hypot(le_x - re_x, le_y - re_y))
        half = max(16, int(iod * HALF_SCALE))
    else:
        half = max(16, int(bw * 0.08))

    rel_tag = p.parent.name if p.parent != SRC_DIR else ""
    prefix = f"{rel_tag}_{p.stem}" if rel_tag else p.stem

    for side, (ex, ey, ec) in [("L", (le_x, le_y, le_c)), ("R", (re_x, re_y, re_c))]:
        if ec <= 0.3:
            continue
        x1, y1 = max(0, int(ex - half)), max(0, int(ey - half))
        x2, y2 = min(W, int(ex + half)), min(H, int(ey + half))
        crop = img[y1:y2, x1:x2]
        if crop.size == 0 or crop.shape[0] < 10 or crop.shape[1] < 10:
            continue

        save_name = f"{prefix}_{side}.jpg"
        cv2.imwrite(str(OUT_DIR / save_name), crop)
        saved_cnt += 1

        # MobileNetV2 전처리 (RGB, /255, mean=0.5, std=0.5)
        inp = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
        inp = cv2.resize(inp, (224, 224)).astype(np.float32) / 255.0
        inp = (inp - 0.5) / 0.5
        inp = np.transpose(inp, (2, 0, 1))[None, ...]

        logits = eye_sess.run(None, {eye_inp_name: inp})[0][0]
        probs = softmax(logits)
        pred = "idx0" if probs[0] >= probs[1] else "idx1"
        if probs[0] >= probs[1]:
            idx0_cnt += 1
        else:
            idx1_cnt += 1

        print(f"{save_name[:30]:<30} | {side:<2} | {crop.shape[1]}x{crop.shape[0]:<4} | {probs[0]:6.3f} | {probs[1]:6.3f} | {pred}")

print("-" * 78)
print(f"저장된 눈 크롭: {saved_cnt}장 (미검출 원본: {no_det_cnt}장) | idx0={idx0_cnt}, idx1={idx1_cnt}")
print(f"저장 위치: {OUT_DIR.resolve()}")
