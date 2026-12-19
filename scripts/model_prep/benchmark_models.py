import re
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

SRC_DIR = Path("../calib_eye_crops")
POSE_MODEL = "yolov8n-pose.onnx"
CANDIDATES = [
    "eye_mobilev2_static.onnx",
    "ocec_p.onnx",
    "ocec_n.onnx",
    "ocec_m.onnx",
    "ocec_m_bs1.onnx",
]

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

def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-np.clip(x, -30, 30)))

def softmax(x):
    e = np.exp(x - np.max(x))
    return e / e.sum()

def preprocess(crop, h, w, layout, norm):
    img = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)
    img = cv2.resize(img, (w, h), interpolation=cv2.INTER_LINEAR).astype(np.float32) / 255.0
    if norm == "m1_1":
        img = (img - 0.5) / 0.5
    elif norm == "imagenet":
        mean = np.array([0.485, 0.456, 0.406], dtype=np.float32)
        std = np.array([0.229, 0.224, 0.225], dtype=np.float32)
        img = (img - mean) / std
    if layout == "NCHW":
        return np.transpose(img, (2, 0, 1))[None, ...]
    return img[None, ...]

def eval_scores(scores, labels):
    scores = np.asarray(scores, dtype=np.float32)
    labels = np.asarray(labels, dtype=np.int32)  # 1=Open, 0=Closed
    open_mean = float(scores[labels == 1].mean())
    closed_mean = float(scores[labels == 0].mean())
    # 점수 방향 자동 판별 (Open이 크면 >=, 작으면 <=)
    open_is_high = open_mean >= closed_mean
    best = (-1.0, 0.0, 0.0, 0.5)
    for th in np.linspace(float(scores.min()) - 1e-4, float(scores.max()) + 1e-4, 200):
        preds = (scores >= th) if open_is_high else (scores <= th)
        acc = float((preds == labels).mean())
        o_acc = float((preds[labels == 1] == 1).mean())
        c_acc = float((preds[labels == 0] == 0).mean())
        if acc > best[0]:
            best = (acc, o_acc, c_acc, float(th))
    return open_mean, closed_mean, open_is_high, best

# 1) Pose 1회 실행 & 정답 매핑 (1~30: Open=1, 31~49: Closed=0)
pose_sess = ort.InferenceSession(POSE_MODEL, providers=["CPUExecutionProvider"])
pose_inp = pose_sess.get_inputs()[0]
pose_h, pose_w = int(pose_inp.shape[2]), int(pose_inp.shape[3])

samples = []
for p in sorted(SRC_DIR.rglob("*.jpg")):
    m = re.search(r"(\d+)", p.stem)
    if not m:
        continue
    num = int(m.group(1))
    if 1 <= num <= 30:
        gt = 1  # Open
    elif 31 <= num <= 49:
        gt = 0  # Closed
    else:
        continue
    img = cv2.imread(str(p))
    if img is None:
        continue
    lb, r, left, top = letterbox(img, (pose_h, pose_w))
    blob = np.transpose(cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0, (2, 0, 1))[None, ...]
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
    samples.append((p.name, gt, img, le, re, iod))

print(f"평가 대상: 총 {len(samples)}장 (Open={sum(s[1]==1 for s in samples)}, Closed={sum(s[1]==0 for s in samples)})")
print(f"\n{'모델':<25} | {'입력':<10} | {'norm':<8} | {'w_sc':>4} | {'Open':>5} | {'Clos':>5} | {'단일눈Acc':>8} | {'양눈평균Acc':>9} | {'Th':>5}")
print("-" * 105)

for mpath in CANDIDATES:
    if not Path(mpath).exists():
        continue
    sess = ort.InferenceSession(mpath, providers=["CPUExecutionProvider"])
    inp = sess.get_inputs()[0]
    out_meta = sess.get_outputs()[0]
    shape = inp.shape
    if len(shape) == 4 and shape[3] == 3:
        layout, mh, mw = "NHWC", int(shape[1]), int(shape[2])
    else:
        layout, mh, mw = "NCHW", int(shape[2]), int(shape[3])

    norms = ["m1_1"] if "mobilev2" in mpath else ["0_1", "imagenet"]
    for norm in norms:
        for w_scale in [0.28, 0.36]:
            eye_scores, eye_labels = [], []
            img_scores, img_labels = [], []
            for name, gt, img, le, re, iod in samples:
                H, W = img.shape[:2]
                half_w = max(12, int(iod * w_scale))
                # 모델의 가로:세로 비율(mw:mh)에 맞춰 왜곡 없이 크롭
                half_h = max(8, int(half_w * (mh / float(mw))))
                pair_s = []
                for pt in (le, re):
                    if pt[2] <= 0.3:
                        continue
                    x1, y1 = max(0, int(pt[0] - half_w)), max(0, int(pt[1] - half_h))
                    x2, y2 = min(W, int(pt[0] + half_w)), min(H, int(pt[1] + half_h))
                    c = img[y1:y2, x1:x2]
                    if c.size == 0:
                        continue
                    blob = preprocess(c, mh, mw, layout, norm)
                    raw = np.asarray(sess.run(None, {inp.name: blob})[0]).reshape(-1)
                    if raw.size == 2:
                        s = float(softmax(raw)[1])
                    else:
                        v = float(raw[0])
                        s = v if (0.0 <= v <= 1.0) else float(sigmoid(v))
                    eye_scores.append(s)
                    eye_labels.append(gt)
                    pair_s.append(s)
                if pair_s:
                    img_scores.append(float(np.mean(pair_s)))
                    img_labels.append(gt)

            o_m, c_m, _, (e_acc, _, _, e_th) = eval_scores(eye_scores, eye_labels)
            _, _, _, (i_acc, io_acc, ic_acc, i_th) = eval_scores(img_scores, img_labels)
            print(f"{mpath:<25} | {mw}x{mh:<6} | {norm:<8} | {w_scale:4.2f} | {o_m:5.3f} | {c_m:5.3f} | {e_acc*100:7.1f}% | {i_acc*100:8.1f}% | {i_th:5.2f}")
