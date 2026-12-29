"""XeThru X4M200 breathing radar."""
import math, random, struct, time
from .errors import CommandError


# ---- XeThru X4M200 breathing radar ----
def breathing_rates(samples, fs):
    """Every breathing frequency in a chest-distance signal, strongest first: [(rpm, peak ratio)].
    Two rates closer than 4 per minute look like one in a 20 s recording."""
    mean = sum(samples) / len(samples)
    power = {}
    for rpm in range(8, 41):
        w = 2 * math.pi * rpm / 60 / fs
        re = sum((v - mean) * math.cos(w * i) for i, v in enumerate(samples))
        im = sum((v - mean) * math.sin(w * i) for i, v in enumerate(samples))
        power[rpm] = re * re + im * im
    peaks = []                             # the two strongest rates at least 4 per minute apart
    for rpm in sorted(power, key=power.get, reverse=True):
        if len(peaks) < 2 and all(abs(rpm - r) >= 4 for r in peaks):
            peaks.append(rpm)
    first, second = (power[r] for r in peaks)
    average = sum(power.values()) / len(power) + 1e-12
    # background without the two peaks, so two people do not hide each other
    rest = [power[r] for r in power if all(abs(r - p) > 2 for p in peaks)]
    floor = sum(rest) / len(rest) + 1e-12
    pair = second >= 0.3 * first and second / floor > 16       # weaker than 0.3 is leakage or a harmonic
    if not (first / average > 6 or pair):
        return []
    return [(peaks[0], first / average)] + ([(peaks[1], second / floor)] if pair else [])


def breathing_rate(samples, fs):
    """The strongest breathing rate: (rpm or None, peak ratio)."""
    found = breathing_rates(samples, fs)
    return found[0] if found else (None, 0.0)


def sim_radar(world, n, e, rng=random, fs=10, seconds=20):
    """What the radar would see from a pod at (n, e): one trace per 0.4 m distance band that has a chest
    in it, signal plus noise. One noise-only trace if nobody is in range."""
    bands = {}
    for o in world["objects"]:
        away = math.hypot(o["n"] - n, o["e"] - e)
        if o["rpm"] and away < 1.5:
            bands.setdefault(int(away / 0.4), []).append(o)
    return [[sum(4 * math.sin(2 * math.pi * o["rpm"] / 60 * i / fs + k) for k, o in enumerate(bands.get(band, [])))
             + rng.gauss(0, 1.2) for i in range(int(fs * seconds))] for band in sorted(bands) or [0]], fs


def x4_frame(body):
    """XeThru serial framing: 7D, escaped body + XOR checksum, 7E."""
    crc = 0x7D
    for byte in body:
        crc ^= byte
    out = bytearray([0x7D])
    for byte in bytes(body) + bytes([crc]):
        if byte in (0x7D, 0x7E, 0x7F):
            out.append(0x7F)
        out.append(byte)
    return bytes(out) + b"\x7e"


def x4_read(port, deadline):
    """Return the body of the next valid frame, or None at the deadline."""
    buf, escaped = bytearray(), False
    while time.monotonic() < deadline:
        c = port.read(1)
        if not c:
            continue
        byte = c[0]
        if not escaped and byte == 0x7F:
            escaped = True
            continue
        if not escaped and byte == 0x7D:
            buf = bytearray([0x7D])
        elif not escaped and byte == 0x7E and len(buf) > 2:
            crc = 0
            for x in buf[:-1]:
                crc ^= x
            if crc == buf[-1]:
                return bytes(buf[1:-1])
            buf = bytearray()
        elif buf:
            buf.append(byte)
        escaped = False
    return None


def real_radar(port, seconds=30):
    """Configure the X4M200 for respiration and wait for a breathing report."""
    cmd = lambda *parts: port.write(x4_frame(b"".join(parts)))
    le = lambda v: struct.pack("<I", v)
    for body in (b"\x20\x13", b"\x21" + le(0x064E57AD), b"\x41\x10" + le(0x2375A16C) + le(1), b"\x20\x01"):
        cmd(body)
        reply = x4_read(port, time.monotonic() + 3)
        while reply and reply[0] not in (0x10, 0x20):   # skip data until ACK / ERROR
            reply = x4_read(port, time.monotonic() + 3)
        if not reply or reply[0] != 0x10:
            raise CommandError("Radar did not acknowledge configuration")
    rates, frames, end = [], 0, time.monotonic() + seconds
    try:
        while len(rates) < 5 and time.monotonic() < end:
            m = x4_read(port, end)
            # body = recv_buf without start byte: id at 1..4, state at 9, rpm at 13..16
            if m and len(m) >= 17 and m[0] == 0x50 and m[1:5] == le(0x2375A16C):
                frames += 1
                if m[9] == 0:
                    rates.append(struct.unpack("<f", m[13:17])[0])
    finally:
        cmd(b"\x20\x13")
    if not frames:
        raise CommandError("Radar sent no data - scan is NOT a negative result")
    return (round(sorted(rates)[len(rates) // 2]) if len(rates) >= 3 else None), len(rates) / 5
