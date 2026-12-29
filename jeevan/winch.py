"""Sensor pod winch."""
import asyncio, math, time
from . import config as cfg


# ---- Sensor pod winch ----
async def sim_winch(pay, target):
    """Practice motor moving at cfg.SIM_WINCH_RATE."""
    last = time.monotonic()
    while abs(target - pay.drop) > 1e-6:
        await asyncio.sleep(0.05)
        now = time.monotonic()
        most, last = cfg.SIM_WINCH_RATE * (now - last), now
        step = max(-most, min(most, target - pay.drop))
        pay.drop += step


async def real_winch(pay, target):
    """MAVLink winch on the flight controller. Positive length lets line out.
    shortcut: length is estimated from time, use winch status/encoder feedback once you have it."""
    winch, change = pay.drone.sys.winch, target - pay.drop
    if not change:
        return
    await winch.relative_length_control(0, change, cfg.WINCH_RATE)
    start, begun = pay.drop, time.monotonic()
    try:
        while abs(pay.drop - target) > 1e-6:
            await asyncio.sleep(0.1)
            moved = min(abs(change), (time.monotonic() - begun) * cfg.WINCH_RATE)
            pay.drop = start + math.copysign(moved, change)
    except asyncio.CancelledError:
        await winch.hold(0)
        raise
