from .line_of_sight import visible

MODES = ("none", "single", "until_stable")


def remove_collinear(cells):
    if len(cells) < 3:
        return list(cells)
    out = [cells[0]]
    for prev, cur, nxt in zip(cells, cells[1:], cells[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            out.append(cur)
    out.append(cells[-1])
    return out


def shortcut_pass(costmap, waypoints):
    if len(waypoints) < 3:
        return list(waypoints)
    out = [waypoints[0]]
    i = 0
    while i < len(waypoints) - 1:
        j = len(waypoints) - 1
        while j > i + 1 and not visible(costmap, waypoints[i], waypoints[j]):
            j -= 1
        out.append(waypoints[j])
        i = j
    return out


def smooth(costmap, cells, mode="until_stable", max_iterations=50):
    if mode not in MODES:
        raise ValueError(f"unknown smoothing mode '{mode}'")
    waypoints = remove_collinear(cells)
    if mode == "none":
        return waypoints, 0
    iterations = 0
    while iterations < max_iterations:
        nxt = shortcut_pass(costmap, waypoints)
        iterations += 1
        if nxt == waypoints or mode == "single":
            waypoints = nxt
            break
        waypoints = nxt
    return waypoints, iterations
