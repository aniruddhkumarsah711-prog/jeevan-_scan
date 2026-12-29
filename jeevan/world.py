"""Random practice site. Only simulated sensors read it."""
import math, random


def make_world(route, seed=None):
    """A random test site near the route. The controller never reads this; only simulated sensors do."""
    rng = random.Random(seed)
    path = [(0.0, 0.0)] + route

    def near_route():
        i = rng.randrange(1, len(path))
        (n0, e0), (n1, e1), k = path[i - 1], path[i], rng.random()
        return n0 + (n1 - n0) * k + rng.uniform(-1.5, 1.5), e0 + (e1 - e0) * k + rng.uniform(-1.5, 1.5)

    objects = []

    def add(kind, n, e, temp, rpm=0.0):
        objects.append({"kind": kind, "n": n, "e": e, "temp": temp, "rpm": rpm, "heading": rng.uniform(0, 360)})

    def clear(n, e, metres, kinds=("person", "debris", "fire")):
        return all(math.hypot(n - o["n"], e - o["e"]) >= metres for o in objects if o["kind"] in kinds)

    wanted, placed = rng.randint(1, 7), 0          # how many people, alone or in small groups: all by chance
    for _ in range(300):                           # bounded: a very short route may not hold everyone
        if placed >= wanted:
            break
        n, e = near_route()
        if math.hypot(n, e) < 4 or not clear(n, e, 3.5):
            continue
        group = [(n, e)]
        for _ in range(min(rng.choices((1, 2, 3), (6, 3, 1))[0], wanted - placed) - 1):
            angle, gap = rng.uniform(0, 2 * math.pi), rng.uniform(0.9, 1.5)
            m = n + gap * math.cos(angle), e + gap * math.sin(angle)
            if all(math.dist(m, q) >= 0.9 for q in group):
                group.append(m)
        for n, e in group:
            add("person", n, e, rng.uniform(29, 36), rng.uniform(10, 24))
        placed += len(group)
    for kind, count, temps in (("debris", rng.randint(0, 3), (30, 38)), ("fire", rng.randint(0, 2), (120, 190))):
        for _ in range(100):
            if not count:
                break
            n, e = near_route()
            if clear(n, e, 1.2, ("person",)):      # not drawn on top of someone
                add(kind, n, e, rng.uniform(*temps))
                count -= 1
    boxes, wanted = [], rng.randint(2, 5)          # (north, east, half width, height)
    for _ in range(300):
        if len(boxes) == wanted:
            break
        n, e = near_route()
        cn, ce = (sum(c) / len(route) for c in zip(*route))      # middle of the search loop
        away = rng.uniform(7, 10) / (math.hypot(n - cn, e - ce) or 1)
        n, e = n + (n - cn) * away, e + (e - ce) * away
        if math.hypot(n, e) > 8 and all(math.hypot(n - o["n"], e - o["e"]) > 4 for o in objects):
            boxes.append((n, e, rng.uniform(1.5, 3), rng.uniform(5, 16)))
    return {"objects": objects, "boxes": boxes}
