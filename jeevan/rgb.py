"""Visible camera and person recognition."""
import base64, math, random
from . import config as cfg


# ---- Hadron visible camera ----
def detect_people(frame, net, threshold=0.4):
    """YOLO (COCO, ONNX) -> boxes [(x, y, w, h)] as fractions of the picture, class 'person' only."""
    import cv2
    net.setInput(cv2.dnn.blobFromImage(frame, 1 / 255, (640, 640), swapRB=True))
    out = net.forward()[0]                 # 84 rows: cx, cy, w, h, 80 class scores
    scores = out[4]                        # class 0 = person
    boxes, confs = [], []
    for i in (scores > threshold).nonzero()[0]:
        cx, cy, w, h = (float(v) / 640 for v in out[:4, i])
        boxes.append([int((cx - w / 2) * 1000), int((cy - h / 2) * 1000), int(w * 1000), int(h * 1000)])
        confs.append(float(scores[i]))
    keep = cv2.dnn.NMSBoxes(boxes, confs, threshold, 0.5)
    return [tuple(v / 1000 for v in boxes[int(i)]) for i in keep]


def detect_standing(frame):
    """OpenCV's built-in people detector. No model file needed, but it only finds upright, whole people."""
    import cv2, numpy as np
    if not hasattr(cv2, "HOGDescriptor"):
        return []
    hog = cv2.HOGDescriptor()
    hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
    scale = min(1.0, 640 / frame.shape[1])
    small = cv2.resize(frame, None, fx=scale, fy=scale)
    h, w = small.shape[:2]
    if w < 64 or h < 128:
        return []
    boxes, weights = hog.detectMultiScale(small, winStride=(8, 8), padding=(8, 8), scale=1.05)
    return [(x / w, y / h, bw / w, bh / h) for (x, y, bw, bh), s in zip(boxes, np.ravel(weights)) if s > 0.5]


def read_rgb(cap, net=None, fallback=None):
    """Returns (jpeg as base64, person boxes)."""
    import cv2
    ok, frame = cap.read()
    if not ok:
        return None
    boxes = detect_people(frame, net) if net is not None else fallback(frame) if fallback else []
    small = cv2.resize(frame, (320, 240))
    for x, y, w, h in boxes:
        cv2.rectangle(small, (int(x * 320), int(y * 240)), (int((x + w) * 320), int((y + h) * 240)), (0, 255, 0), 2)
    ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
    return (base64.b64encode(jpg.tobytes()).decode(), boxes) if ok else None


def sim_rgb_people(world, n, e, alt, rng=random):
    """What a person detector would report: (u, v) of visible people, sometimes missing one."""
    width = 2 * max(alt, 1.0) * math.tan(math.radians(cfg.RGB_HFOV / 2))
    seen = []
    for o in world["objects"]:
        u, v = 0.5 + (o["e"] - e) / width, 0.5 - (o["n"] - n) / (width * 0.75)
        if o["kind"] == "person" and 0 <= u <= 1 and 0 <= v <= 1 and rng.random() < 0.6:
            seen.append((u, v))
    return seen
