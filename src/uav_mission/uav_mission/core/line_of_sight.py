import math


def supercover(a, b):
    r0, c0 = a
    r1, c1 = b
    dr = r1 - r0
    dc = c1 - c0
    n = max(abs(dr), abs(dc))
    if n == 0:
        return [a]
    cells = []
    steps = 4 * n
    seen = set()
    for i in range(steps + 1):
        t = i / steps
        r = r0 + dr * t
        c = c0 + dc * t
        for cell in {(math.floor(r + 0.5), math.floor(c + 0.5))}:
            if cell not in seen:
                seen.add(cell)
                cells.append(cell)
    return cells


def visible(costmap, a, b):
    return all(not costmap.is_blocked(r, c) for r, c in supercover(a, b))
