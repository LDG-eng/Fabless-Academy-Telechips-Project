import re
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye")
FACE_OUT_DIR = Path("calib_faces_cropped")
FACE_OUT_DIR.mkdir(parents=True, exist_ok=True)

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

def preprocess_hf(bgr_img):
    # preprocessor_config.json 동일 적용: shortest_edge=256 -> center_crop=224 -> RGB -> [-1, 1]
    rgb = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    scale = 256.0 / min(h, w)
    nw, nh = max(224, int(round(w * scale))), max(224, int(round(h * scale)))
    resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    y0, x0 = (nh - 224) // 2, (nw - 224) // 2
    crop = resized[y0:y0 + 224, x0:x0 + 224]
    x = (crop.astype(np.float32) / 255.0 - 0.5) / 0.5
    return np.transpose(x, (2, 0, 1))[None, ...]

def predict(sess, inp_name, bgr_img):
    logits = sess.run(None, {inp_name: preprocess_hf(bgr_img)})[0][0]
    e = np.exp(logits - np.max(logits))
    probs = e / e.sum()  # probs[0]=Closed, probs[1]=Open
    return int(np.argmax(probs)), float(probs[0]), float(probs[1])

exts = ("*.jpg", "*.jpeg", "*.png", "*.bmp", "*.JPG", "*.PNG")
img_paths = sorted([p for ext in exts for p in SRC_DIR.rglob(ext)], key=lambda p: (get_num(p), p.name))
print(f"Found {len(img_paths)} images in {SRC_DIR.resolve()}")

pose_sess = ort.InferenceSession(POSE_MODEL, providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

eye_sess = ort.InferenceSession(EYE_MODEL, providers=["CPUExecutionProvider"])
eye_inp_name = eye_sess.get_inputs()[0].name

stats = {
    "A_원본그대로": {"ok": 0, "tot": 0, "wrong": []},
    "B_얼굴크롭":   {"ok": 0, "tot": 0, "wrong": []},
    "C_눈개별크롭": {"ok": 0, "tot": 0, "wrong": []},
}

print(f"{'번호':>4} | {'파일명':<20} | {'정답':<6} | {'A:원본(Open확률)':<16} | {'B:얼굴크롭(Open확률)':<20} | {'C:눈크롭'}")
print("-" * 92)

for idx, p in enumerate(img_paths, start=1):
    num = get_num(p)
    if num == -1:
        num = idx
    if 1 <= num <= 30:
        gt = 1  # Open
    elif 31 <= num <= 49:
        gt = 0  # Closed
    else:
        continue

    img = cv2.imread(str(p))
    if img is None:
        continue
    H, W = img.shape[:2]

    # A. 원본 그대로
    pred_a, _, p_open_a = predict(eye_sess, eye_inp_name, img)
    stats["A_원본그대로"]["tot"] += 1
    if pred_a == gt:
        stats["A_원본그대로"]["ok"] += 1
    else:
        stats["A_원본그대로"]["wrong"].append(num)

    # YOLOv8n-pose 추론
    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = np.transpose(cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
    out = pose_sess.run(None, {pose_inp.name: blob})[0][0]
    if out.shape[0] == 56:
        out = out.T
    best = out[int(np.argmax(out[:, 4]))]

    pred_b_str, pred_c_str = "미검출", "미검출"
    if best[4] >= 0.25:
        kpts = best[5:].reshape(17, 3)
        head = []
        for k in range(5):  # 0:코, 1:왼눈, 2:오른눈, 3:왼귀, 4:오른귀
            kx, ky, kc = (kpts[k, 0] - left) / r, (kpts[k, 1] - top) / r, kpts[k, 2]
            head.append((kx, ky, kc))

        valid = [(x, y) for x, y, c in head if c > 0.3]
        if valid:
            # B. 얼굴 전체 정사각형 크롭
            if head[0][2] > 0.3:  # 코 기준 중심
                cx, cy = head[0][0], head[0][1]
            else:
                cx = float(np.mean([v[0] for v in valid]))
                cy = float(np.mean([v[1] for v in valid]))

            if head[1][2] > 0.3 and head[2][2] > 0.3:
                iod = float(np.hypot(head[1][0] - head[2][0], head[1][1] - head[2][1]))
                half = max(40, int(iod * 1.8))
            elif head[3][2] > 0.3 and head[4][2] > 0.3:
                ed = float(np.hypot(head[3][0] - head[4][0], head[3][1] - head[4][1]))
                half = max(40, int(ed * 0.95))
            else:
                half = max(40, int((best[2] / r) * 0.28))

            fx1, fy1 = max(0, int(cx - half)), max(0, int(cy - half))
            fx2, fy2 = min(W, int(cx + half)), min(H, int(cy + half))
            face_crop = img[fy1:fy2, fx1:fx2]

            if face_crop.size > 0:
                cv2.imwrite(str(FACE_OUT_DIR / f"{num:02d}_{'open' if gt==1 else 'closed'}.jpg"), face_crop)
                pred_b, _, p_open_b = predict(eye_sess, eye_inp_name, face_crop)
                stats["B_얼굴크롭"]["tot"] += 1
                if pred_b == gt:
                    stats["B_얼굴크롭"]["ok"] += 1
                else:
                    stats["B_얼굴크롭"]["wrong"].append(num)
                pred_b_str = f"{'Open' if pred_b==1 else 'Closed'}({p_open_b:.2f})"

            # C. 눈 개별 크롭 (양쪽 눈 중 하나라도 Open이면 Open, 둘 다 Closed면 Closed)
            eye_preds = []
            eye_half = max(16, int(half * 0.22))
            for k in (1, 2):
                ex, ey, ec = head[k]
                if ec > 0.3:
                    ex1, ey1 = max(0, int(ex - eye_half)), max(0, int(ey - eye_half))
                    ex2, ey2 = min(W, int(ex + eye_half)), min(H, int(ey + eye_half))
                    ecrop = img[ey1:ey2, ex1:ex2]
                    if ecrop.size > 0 and min(ecrop.shape[:2]) >= 10:
                        ep, _, _ = predict(eye_sess, eye_inp_name, ecrop)
                        eye_preds.append(ep)
            if eye_preds:
                pred_c = 1 if (1 in eye_preds) else 0
                stats["C_눈개별크롭"]["tot"] += 1
                if pred_c == gt:
                    stats["C_눈개별크롭"]["ok"] += 1
                else:
                    stats["C_눈개별크롭"]["wrong"].append(num)
                pred_c_str = "Open" if pred_c == 1 else "Closed"

    gt_str = "Open" if gt == 1 else "Closed"
    pred_a_str = f"{'Open' if pred_a==1 else 'Closed'}({p_open_a:.2f})"
    print(f"{num:4d} | {p.name[:20]:<20} | {gt_str:<6} | {pred_a_str:<16} | {pred_b_str:<20} | {pred_c_str}")

print("\n=== 방식별 정확도 요약 ===")
for k, v in stats.items():
    acc = (v["ok"] / v["tot"] * 100) if v["tot"] else 0.0
    print(f"{k:<12}: {v['ok']}/{v['tot']} ({acc:.1f}%) | 오분류 번호: {v['wrong']}")
