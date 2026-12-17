import math

SQRT2 = math.sqrt(2.0)


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def diagonal(a, b):
    dr = abs(a[0] - b[0])
    dc = abs(a[1] - b[1])
    return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)


def euclidean(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def zero(a, b):
    return 0.0


HEURISTICS = {
    "manhattan": manhattan,
    "diagonal": diagonal,
    "euclidean": euclidean,
    "none": zero,
}
