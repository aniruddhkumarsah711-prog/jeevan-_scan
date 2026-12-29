"""Combines thermal, RGB and radar."""


# ---- Sensor fusion ----
def fuse(heat_score, seen_rgb, rpm, radar_quality):
    """Confidence points, same weights as the dashboard bars: thermal 35, RGB 25, radar 40."""
    return round(35 * heat_score), 25 if seen_rgb else 0, round(40 * radar_quality) if rpm else 0


def triage(thermal, rgb, radar):
    """Rescue priority from what each sensor saw (points from fuse)."""
    if radar and (thermal or rgb):
        return "P1", "breathing person confirmed by two sensors"
    if radar:
        return "P2", "UNCONFIRMED, radar only: may be a covered person"
    if thermal and rgb:
        return "P2", "person seen, no breathing found"
    return "P3", "weak sighting, check on foot"
