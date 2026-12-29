"""Livox Mid-360, mapping and obstacle check."""
import math, socket, struct, threading, time
from . import config as cfg


# ---- Livox Mid-360 LiDAR, mapping, obstacle avoidance ----
# Points are (forward, left, up) metres from the drone. Assumes the unit is mounted
# upside down, so it looks mostly downwards (about -52 to +7 degrees).
def sim_lidar(world, n, e, alt):
    points = []
    for az in range(0, 360, 4):
        for el in range(-52, 8, 4):
            a, b = math.radians(az), math.radians(el)
            d = (math.cos(b) * math.cos(a), -math.cos(b) * math.sin(a), math.sin(b))  # north, east, up
            best = 40.0
            for bn, be, half, height in world["boxes"]:
                lo, hi = 0.0, best
                for o, v, mn, mx in ((n, d[0], bn - half, bn + half), (e, d[1], be - half, be + half),
                                     (alt, d[2], 0.0, height)):
                    if abs(v) < 1e-9:
                        if not mn <= o <= mx:
                            break
                        continue
                    t0, t1 = sorted(((mn - o) / v, (mx - o) / v))
                    lo, hi = max(lo, t0), min(hi, t1)
                    if lo > hi:
                        break
                else:
                    best = lo
            if best < 40.0:
                points.append((best * d[0], -best * d[1], best * d[2]))
    return points


def parse_livox(packet):
    """Mid-360 point packet: 36-byte header, then 14-byte Cartesian points in mm (data_type 1)."""
    if len(packet) < 36 or packet[10] != 1:
        return []
    count = min(struct.unpack_from("<H", packet, 5)[0], (len(packet) - 36) // 14)
    pts = (struct.unpack_from("<iii", packet, 36 + 14 * i) for i in range(count))
    return [(x / 1000, y / 1000, z / 1000) for x, y, z in pts if x or y or z]


def start_lidar(port, store):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))

    def listen():
        while True:
            pts = parse_livox(sock.recv(2000))
            now = time.monotonic()
            store.extend((now, p) for p in pts[::4] if math.hypot(*p) > 0.8)  # skip own airframe
    threading.Thread(target=listen, daemon=True).start()


def to_world(points, yaw):
    """Body (forward, left, up) -> offsets (north, east, up)."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return [(x * c + y * s, x * s - y * c, z) for x, y, z in points]


def update_map(grid, rel, n, e, alt):
    """1 m cells holding the tallest thing seen."""
    for dn, de, up in rel:
        height = alt + up
        if height > 1.0 and math.hypot(n + dn, e + de) < cfg.MAX_RADIUS_M + 20:
            cell = (round(n + dn), round(e + de))
            grid[cell] = max(height, grid.get(cell, 0))


def path_blocked(rel, dn, de, look=8.0, below=2.0):
    """Are there points in a 4 m wide corridor toward the next waypoint, near or above flight height?"""
    dist = math.hypot(dn, de)
    if dist < 0.5:
        return False
    un, ue = dn / dist, de / dist
    hits = sum(1 for pn, pe, up in rel
               if up > -below and 0.5 < pn * un + pe * ue < min(look, dist + 1) and abs(pe * un - pn * ue) < 2.0)
    return hits >= 5
