"""Measure the camera detector on YOUR OWN photos, so you can quote real numbers.

    python score.py folder_with_people folder_without_people [--model yolov8n.onnx]
"""
import argparse
from pathlib import Path
import cv2
from jeevan.rgb import detect_people, detect_standing

ap = argparse.ArgumentParser()
ap.add_argument("with_people")
ap.add_argument("without_people")
ap.add_argument("--model")
a = ap.parse_args()
net = cv2.dnn.readNetFromONNX(a.model) if a.model else None


def count(folder):
    """(photos where a person was reported, photos read)"""
    hits = total = 0
    for f in sorted(Path(folder).iterdir()):
        img = cv2.imread(str(f))
        if img is None:
            continue
        total += 1
        found = bool(detect_people(img, net) if net is not None else detect_standing(img))
        hits += found
        print(f"{'person   ' if found else 'no person'}  {f}")
    if not total:
        raise SystemExit(f"No readable photos in {folder}")
    return hits, total


hit, n = count(a.with_people)
false, m = count(a.without_people)
print(f"\nDetector: {a.model or 'OpenCV built-in (upright people only)'}")
print(f"Found a person in {hit} of {n} photos that have one.")
print(f"False alarm in {false} of {m} photos that have none.")
