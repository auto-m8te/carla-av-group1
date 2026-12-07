"""Before/after comparison of Prithiv's Lanebot ideas on the same navigation seeds.

    python -m analysis.prithiv_eval --out ../report/figures

Reads   results_nav2/               Run D  (pure pursuit, lights ignored)
        results_nav_stanley_full/   Run E1 (Stanley, lights ignored)
        results_nav_lights_full/    Run E2 (Stanley + traffic lights)
        results_city/               Run F  (pedestrian crossing, emergency vehicle)
Writes  prithiv_eval.json (numbers for the slides/report) and prithiv_before_after.png.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

GOAL_RADIUS_M = 6.0
RUNS = {
    "before": "results_nav2",
    "stanley": "results_nav_stanley_full",
    "lights": "results_nav_lights_full",
}
CITY = "results_city"


def read_rows(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open(newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def truthy(value: str | None) -> bool:
    return str(value).strip().lower() in ("true", "1", "yes")


def reached_goal(root: Path, town: str, run: str) -> bool:
    ticks = read_rows(root / town / f"route_run{run}.csv")
    if not ticks:
        return False
    remaining = ticks[-1].get("route_remaining", "")
    try:
        return float(remaining) <= GOAL_RADIUS_M
    except ValueError:
        return False


def mean(values: list[float]) -> float | None:
    return sum(values) / len(values) if values else None


def nav_stats(root: Path) -> dict | None:
    rows = read_rows(root / "per_run.csv")
    if not rows:
        return None
    route = [r for r in rows if r["scenario"] == "route"]
    obst = [r for r in rows if r["scenario"] == "route_obstacle"]
    has_lights = any(r.get("red_light_violations") not in (None, "") for r in route + obst)
    violations = sum(int(float(r.get("red_light_violations") or 0)) for r in route + obst)
    lane_max = [float(r["lane_max_m"]) for r in route if r.get("lane_max_m")]
    lane_rms = [float(r["lane_rms_m"]) for r in route if r.get("lane_rms_m")]
    return {
        "route_runs": len(route),
        "strict": sum(truthy(r["success"]) for r in route),
        "goal": sum(reached_goal(root, r["town"], r["run"]) for r in route),
        "obstacle_runs": len(obst),
        "obstacle_ok": sum(truthy(r["success"]) for r in obst),
        "collisions": sum(truthy(r["collision"]) for r in rows),
        "violations": violations if has_lights else None,
        "lane_rms": mean(lane_rms),
        "lane_max": mean(lane_max),
        "lane_max_median": sorted(lane_max)[len(lane_max) // 2] if lane_max else None,
        "time": mean([float(r["time_s"]) for r in route if r.get("time_s")]),
    }


def city_stats(root: Path) -> dict | None:
    rows = read_rows(root / "per_run.csv")
    if not rows:
        return None
    out = {}
    for scen in ("pedestrian_crossing", "emergency_vehicle"):
        sel = [r for r in rows if r["scenario"] == scen]
        gaps = [float(r["min_gap_m"]) for r in sel if r.get("min_gap_m")]
        out[scen] = {
            "runs": len(sel),
            "ok": sum(truthy(r["success"]) for r in sel),
            "collisions": sum(truthy(r["collision"]) for r in sel),
            "min_gap": min(gaps) if gaps else None,
            "towns": len({r["town"] for r in sel}),
            "near_misses": sum(int(float(r.get("near_misses") or 0)) for r in sel),
        }
    return out


def frac(stats: dict | None, key: str, total: str) -> str:
    return "–" if stats is None else f"{stats[key]}/{stats[total]}"


def build_json(nav: dict, city: dict | None) -> dict:
    b, s, l = nav["before"], nav["stanley"], nav["lights"]
    res = {
        "before_strict": frac(b, "strict", "route_runs"),
        "before_goal": frac(b, "goal", "route_runs"),
        "before_obstacle": frac(b, "obstacle_ok", "obstacle_runs"),
        "before_collisions": "–" if b is None else str(b["collisions"]),
        "stanley_strict": frac(s, "strict", "route_runs"),
        "stanley_goal": frac(s, "goal", "route_runs"),
        "stanley_obstacle": frac(s, "obstacle_ok", "obstacle_runs"),
        "stanley_collisions": "–" if s is None else str(s["collisions"]),
        "lights_strict": frac(l, "strict", "route_runs"),
        "lights_goal": frac(l, "goal", "route_runs"),
        "lights_obstacle": frac(l, "obstacle_ok", "obstacle_runs"),
        "lights_violations": "–" if l is None or l["violations"] is None else str(l["violations"]),
        "lights_collisions": "–" if l is None else str(l["collisions"]),
        "raw": {"nav": nav, "city": city},
    }
    if city:
        res["city"] = city
    lane = lambda st: "–" if st is None or st["lane_max_median"] is None else f"{st['lane_max_median']:.2f} m"  # noqa: E731
    res["note"] = (f"Median max. offset from the route: {lane(b)} before, {lane(s)} Stanley, {lane(l)} Stanley + lights; "
                   "a few lane changes overshoot more with Stanley. Strict = never >1.5 m off the route outside "
                   "junctions; goal = ended within 6 m of the destination.")
    res["speaker"] = ("Same six towns, same random seeds, so the routes and obstacles are identical. "
                      f"Pure pursuit kept {res['before_strict']} routes within 1.5 m; Stanley steering from Prithiv's "
                      f"Lanebot gives {res['stanley_strict']}. With traffic lights obeyed as well it is "
                      f"{res['lights_strict']}, with {res['lights_violations']} red lights crossed. Stanley fixes the corner cutting at "
                      "junction exits, but overshoots a few planned lane changes, so it is not a free win. "
                      f"Collisions: {res['before_collisions']}, {res['stanley_collisions']} and {res['lights_collisions']}.")
    return res


def plot(nav: dict, out: Path) -> None:
    labels = ["Pure pursuit\n(Run D)", "+ Stanley\n(Run E1)", "+ Stanley + lights\n(Run E2)"]
    keys = ["before", "stanley", "lights"]
    metrics = [("strict", "Strict route success"), ("goal", "Reached goal"), ("obstacle_ok", "Obstacle stop")]
    colors = ["#7A8291", "#3B6EA8", "#2E8B57"]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), dpi=170, gridspec_kw={"width_ratios": [1.7, 1]})
    ax = axes[0]
    width = 0.26
    for k_i, key in enumerate(keys):
        st = nav[key]
        if st is None:
            continue
        vals = [100 * st[m] / max(1, st["route_runs"] if m != "obstacle_ok" else st["obstacle_runs"]) for m, _ in metrics]
        xs = [i + (k_i - 1) * width for i in range(len(metrics))]
        bars = ax.bar(xs, vals, width, color=colors[k_i], label=labels[k_i].replace("\n", " "))
        for bar, v in zip(bars, vals):
            ax.text(bar.get_x() + bar.get_width() / 2, v + 1.5, f"{v:.0f}%", ha="center", fontsize=8)
    ax.set_xticks(range(len(metrics)))
    ax.set_xticklabels([m[1] for m in metrics])
    ax.set_ylim(0, 112)
    ax.set_ylabel("% of 30 runs")
    ax.legend(fontsize=8, frameon=False, loc="lower right")
    ax.set_title("Navigation, same 6 towns and seeds", loc="left", fontsize=11, fontweight="bold")
    ax2 = axes[1]
    vals = [nav[k]["lane_max_median"] if nav[k] else 0 for k in keys]
    bars = ax2.bar(range(3), vals, color=colors)
    for bar, v in zip(bars, vals):
        ax2.text(bar.get_x() + bar.get_width() / 2, v + 0.03, f"{v:.2f} m", ha="center", fontsize=8)
    ax2.axhline(1.5, color="#C0392B", lw=1, ls="--")
    ax2.text(2.45, 1.52, "1.5 m limit", color="#C0392B", fontsize=8, ha="right", va="bottom")
    ax2.set_xticks(range(3))
    ax2.set_xticklabels(labels, fontsize=8)
    ax2.set_title("Median max. offset from route", loc="left", fontsize=11, fontweight="bold")
    for a in axes:
        for side in ("top", "right"):
            a.spines[side].set_visible(False)
    fig.tight_layout()
    fig.savefig(out / "prithiv_before_after.png")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../report/figures")
    out = Path(ap.parse_args().out)
    nav = {k: nav_stats(Path(v)) for k, v in RUNS.items()}
    city = city_stats(Path(CITY))
    data = build_json(nav, city)
    (out / "prithiv_eval.json").write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    plot(nav, out)
    print(json.dumps({k: v for k, v in data.items() if k != "raw"}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
