import csv
import glob
import json
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

COLUMNS = [
    ("run", "Запуск"),
    ("safety_margin", "Відступ, м"),
    ("result", "Результат"),
    ("planned_length_m", "Запланована довжина, м"),
    ("flown_distance_m", "Пройдено, м"),
    ("planning_time_ms_total", "Час планування, мс"),
    ("expanded_cells_initial", "Розгорнуті клітини"),
    ("straight_moves", "Гориз./верт. переходи"),
    ("diagonal_moves", "Діагональні переходи"),
    ("turns", "Повороти"),
    ("replans", "Перебудови"),
    ("mission_time_s", "Тривалість місії, с"),
    ("min_obstacle_distance_m", "Мін. відстань, м"),
    ("max_waypoint_error_m", "Макс. похибка точки, м"),
    ("mean_waypoint_error_m", "Сер. похибка точки, м"),
]


def load_runs(root):
    runs = []
    for d in sorted(glob.glob(os.path.join(root, "*"))):
        f = os.path.join(d, "summary.json")
        if not os.path.exists(f):
            continue
        with open(f) as fh:
            s = json.load(fh)
        s["dir"] = d
        s["run_id"] = os.path.basename(d).split("_" + s["run"])[0]
        s["safety_margin"] = s.get("parameters", {}).get("planner_node", {}).get("safety_margin")
        runs.append(s)
    return runs


def latest_runs(runs):
    latest = {}
    for s in runs:
        latest[s["run"]] = s
    return list(latest.values())


def write_table(runs, out):
    with open(os.path.join(out, "results.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Ідентифікатор"] + [title for _, title in COLUMNS])
        for s in runs:
            w.writerow([s["run_id"]] + [s.get(k) for k, _ in COLUMNS])


def write_mean_table(runs, out):
    groups = {}
    for s in runs:
        groups.setdefault(s["run"], []).append(s)
    numeric = [k for k, _ in COLUMNS if k not in ("run", "result", "safety_margin")]
    with open(os.path.join(out, "results_mean.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Запуск", "Кількість запусків", "Успішних"] + [t for k, t in COLUMNS if k in numeric])
        for name, items in groups.items():
            ok = [s for s in items if s.get("success")]
            base = ok or items
            row = [name, len(items), len(ok)]
            for k in numeric:
                vals = [s.get(k) for s in base if isinstance(s.get(k), (int, float))]
                row.append(round(sum(vals) / len(vals), 3) if vals else "")
            w.writerow(row)


def draw_run(s, out):
    d = s["dir"]
    fig, ax = plt.subplots(figsize=(9, 4.2))
    m = os.path.join(d, "map.npz")
    if os.path.exists(m):
        z = np.load(m)
        data = z["data"].astype(float)
        img = np.where(data < 0, 0.75, np.where(data >= 50, 0.0, 1.0))
        res = float(z["resolution"])
        ox, oy = z["origin"]
        ax.imshow(img, origin="lower", cmap="gray", vmin=0, vmax=1,
                  extent=[ox, ox + data.shape[1] * res, oy, oy + data.shape[0] * res])
    with open(os.path.join(d, "plans.json")) as f:
        plans = json.load(f)
    shown = set()
    for p in plans:
        if not p.get("found"):
            continue
        pts = np.array(p["points"])
        blocked = p.get("cause") == "blocked"
        key = (p.get("waypoint"), blocked)
        ax.plot(pts[:, 0], pts[:, 1], "--" if blocked else "-", color="tab:red" if blocked else "tab:blue",
                lw=1.6, alpha=0.9, label=("перебудований шлях" if blocked else "запланований шлях") if key not in shown and (blocked or not shown) else None)
        shown.add(key)
    tr = np.genfromtxt(os.path.join(d, "trajectory.csv"), delimiter=",", names=True)
    if tr.size:
        ax.plot(tr["x"], tr["y"], color="tab:green", lw=1.2, label="фактична траєкторія")
    with open(os.path.join(d, "events.jsonl")) as f:
        events = [json.loads(l) for l in f if l.strip()]
    for e in events:
        if e["event"] == "mission_loaded":
            st = e["data"]["start"]
            tg = np.array(e["data"]["targets"])
            ax.plot(st[0], st[1], "k^", ms=9, label="старт")
            ax.plot(tg[:, 0], tg[:, 1], "o", color="orange", ms=8, mec="k", label="контрольні точки")
            for i, (x, y) in enumerate(tg, 1):
                ax.annotate(f"P{i}", (x, y), textcoords="offset points", xytext=(5, 6), fontsize=9)
        if e["event"] == "obstacle_spawned" and e["data"].get("ok"):
            q = e["data"]
            h = q["size"] / 2
            ax.add_patch(plt.Rectangle((q["x"] - h, q["y"] - h), q["size"], q["size"], color="tab:orange", alpha=0.8))
        if e["event"] in ("path_blocked", "obstacle_stop"):
            pass
    ax.set_xlim(-2.6, 8.2)
    ax.set_ylim(-4.3, -0.6)
    ax.set_aspect("equal")
    ax.set_xlabel("x, м")
    ax.set_ylabel("y, м")
    ax.set_title(s["run"])
    ax.legend(loc="lower right", fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(os.path.join(out, f"map_{s['run']}.png"), dpi=130)
    plt.close(fig)


def fmt(v):
    if abs(v) >= 100:
        return f"{v:.0f}"
    if abs(v) >= 10:
        return f"{v:.2f}"
    return f"{v:.3f}"


def draw_margin_study(runs, out):
    study = [s for s in runs if s["run"].startswith("T5_margin")]
    if len(study) < 2:
        return
    margins = sorted({s["safety_margin"] for s in study})
    panels = [
        ("planned_length_m", "Запланована довжина, м"),
        ("expanded_cells_initial", "Розгорнуті клітини"),
        ("min_obstacle_distance_m", "Мінімальна відстань до перешкод, м"),
        ("mission_time_s", "Тривалість місії, с"),
    ]
    fig, axs = plt.subplots(2, 2, figsize=(9, 6.2))
    for ax, (k, title) in zip(axs.ravel(), panels):
        xs, means = [], []
        for m in margins:
            ok = [s[k] for s in study if s["safety_margin"] == m and s.get("success")]
            bad = [s for s in study if s["safety_margin"] == m and not s.get("success")]
            if ok:
                ax.plot([m] * len(ok), ok, "o", color="tab:blue", alpha=0.5, ms=5)
                xs.append(m)
                means.append(sum(ok) / len(ok))
            if bad:
                ax.annotate("місію не завершено", (m, 0.5), xycoords=("data", "axes fraction"), xytext=(-6, 0),
                            textcoords="offset points", rotation=90, ha="center", va="center", fontsize=9, color="tab:red")
                ax.axvline(m, color="tab:red", ls=":", lw=1)
        ax.plot(xs, means, "-", color="tab:blue")
        for x, v in zip(xs, means):
            ax.annotate(fmt(v), (x, v), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=9)
        ax.set_title(title, fontsize=10)
        ax.set_xlabel("безпечний відступ, м")
        ax.set_xticks(margins)
        ax.set_xlim(margins[0] - 0.05, margins[-1] + 0.05)
        ax.grid(alpha=0.3)
        ax.margins(y=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "margin_study.png"), dpi=130)
    plt.close(fig)


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else "logs/runs"
    out = sys.argv[2] if len(sys.argv) > 2 else "results"
    os.makedirs(out, exist_ok=True)
    runs = load_runs(root)
    write_table(runs, out)
    write_mean_table(runs, out)
    for s in latest_runs(runs):
        draw_run(s, out)
    draw_margin_study(runs, out)
    print(f"{len(runs)} runs -> {out}")


if __name__ == "__main__":
    main()
