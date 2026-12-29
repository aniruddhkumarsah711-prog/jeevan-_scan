"""Radiometric thermal camera and body-heat classifier."""
import math, random
from . import config as cfg


# ---- FLIR Hadron thermal camera ----
def sim_thermal(world, n, e, alt, rng=random, w=80, h=64):
    """Downward-looking temperature image. Row 0 = north."""
    width = 2 * max(alt, 1.0) * math.tan(math.radians(cfg.THERMAL_HFOV / 2))
    px = width / w
    img = [[rng.gauss(22, 0.6) for _ in range(w)] for _ in range(h)]
    for o in world["objects"]:
        cx, cy = (o["e"] - e) / px + w / 2, h / 2 - (o["n"] - n) / px
        person = o["kind"] == "person"
        rx, ry = (0.25 / px, 0.75 / px) if person else (0.8 / px, 0.8 / px)
        turn = math.radians(o.get("heading", 0.0))          # compass direction the head points
        c, s, reach = math.cos(turn), math.sin(turn), max(rx, ry)
        for y in range(max(0, int(cy - reach)), min(h, int(cy + reach) + 1)):
            for x in range(max(0, int(cx - reach)), min(w, int(cx + reach) + 1)):
                along = (cy - y) * c + (x - cx) * s                  # pixels towards the head
                across = (x - cx) * c - (cy - y) * s
                if (across / rx) ** 2 + (along / ry) ** 2 <= 1:
                    warm = 2.0 - 3.5 * abs(ry / 2 - along) / ry if person else 0   # head/torso warmer than legs
                    img[y][x] = o["temp"] + warm + rng.gauss(0, 0.3)
    return img


def ambient_temp(img):
    """Surrounding temperature: the middle value of the whole picture."""
    values = sorted(v for row in img for v in row)
    return values[len(values) // 2]


def classify_heat(temps, area_m2, ambient):
    """Body heat or surroundings? Uses contrast, size and how uneven the temperature is.
    Returns (label, score 0..1). Thermal alone cannot prove a person, so radar and RGB confirm."""
    mean = sum(temps) / len(temps)
    if mean > 60:
        return "fire", 0.0
    spread = math.sqrt(sum((t - mean) ** 2 for t in temps) / len(temps))
    score = (0.45 * (0.08 <= area_m2 <= 1.4)          # person sized
             + 0.30 * (spread >= 0.6)                  # bodies are uneven, sheets and slabs are flat
             + 0.25 * min(1.0, abs(mean - ambient) / 6))
    return ("body" if score >= 0.7 else "unsure" if score >= 0.45 else "not body"), score


def find_hotspots(img, px_m=0.086, min_pixels=8):
    """Regions that stand out from their surroundings:
    [(column, row, mean temperature, label, score)]."""
    h, w, ambient = len(img), len(img[0]), ambient_temp(img)

    def cls(t):
        if t > 60:
            return 2
        if cfg.BODY_TEMP[0] <= t <= cfg.BODY_TEMP[1] and abs(t - ambient) >= cfg.MIN_CONTRAST:
            return 1 if t > ambient else -1            # a body can be cooler than hot ground
        return 0

    seen, found = set(), []
    for y in range(h):
        for x in range(w):
            kind = cls(img[y][x])
            if not kind or (x, y) in seen:
                continue
            seen.add((x, y))
            blob, todo = [], [(x, y)]
            while todo:
                cx, cy = todo.pop()
                blob.append((cx, cy))
                for nx, ny in ((cx + 1, cy), (cx - 1, cy), (cx, cy + 1), (cx, cy - 1)):
                    if 0 <= nx < w and 0 <= ny < h and (nx, ny) not in seen and cls(img[ny][nx]) == kind:
                        seen.add((nx, ny))
                        todo.append((nx, ny))
            if len(blob) >= min_pixels:
                temps = [img[b][a] for a, b in blob]
                label, score = classify_heat(temps, len(blob) * px_m ** 2, ambient)
                found.append((sum(p[0] for p in blob) / len(blob), sum(p[1] for p in blob) / len(blob),
                              sum(temps) / len(temps), label, score))
    return found


def ground_offset(u, v, alt, yaw, hfov, aspect):
    """Picture position (0..1) -> metres (north, east) from the drone. Camera points straight down."""
    width = 2 * alt * math.tan(math.radians(hfov / 2))
    fwd, right = (0.5 - v) * width * aspect, (u - 0.5) * width
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return fwd * c - right * s, fwd * s + right * c


def locate(hot, img, n, e, alt, yaw):
    """Thermal pixel -> (north, east)."""
    h, w = len(img), len(img[0])
    dn, de = ground_offset(hot[0] / w, hot[1] / h, alt, yaw, cfg.THERMAL_HFOV, h / w)
    return n + dn, e + de


def read_thermal(cap):
    """Radiometric Boson in high gain Y16: kelvin = counts x 0.01. Downsampled to 80x64."""
    ok, raw = cap.read()
    if not ok or raw is None or raw.dtype.itemsize != 2 or raw.ndim != 2:
        return None
    return (raw[::8, ::8] * 0.01 - 273.15).tolist()
