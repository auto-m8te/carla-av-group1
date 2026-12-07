"""Project schedule (Gantt chart) for Group 1.

    python -m analysis.schedule_gantt --out ../report/figures/schedule_gantt.png
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import date, timedelta

import matplotlib

matplotlib.use("Agg")
import matplotlib.dates as mdates  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

EPIC_COLORS = {
    "E1": "#3B6EA8", "E2": "#2E8B57", "E3": "#E67E22",
    "E4": "#C0392B", "E5": "#8E44AD", "E6": "#7A8291",
}


@dataclass(frozen=True)
class Task:
    epic: str
    name: str
    start: date
    end: date      # inclusive
    owner: str
    support: str


def d(day: int, month: int = 11) -> date:
    return date(2026, month, day)


TASKS: tuple[Task, ...] = (
    Task("E6", "Kick-off: roles, Trello board, epics", d(3), d(5), "Prithiv", "all"),
    Task("E1", "Interface contract (steering, obstacle distance)", d(4), d(7), "Prithiv", "Omar"),
    Task("E6", "Literature research (lane, LiDAR, planning)", d(5), d(14), "Adil", "Abir, Khalid"),
    Task("E1", "CARLA 0.9.16 + Python env + GitHub repo", d(6), d(11), "Prithiv", "Omar"),
    Task("E4", "Stop-or-avoid decision logic, speed control", d(10), d(16), "Omar", "Abir"),
    Task("E3", "LiDAR obstacle detection + adjacent-lane check", d(10), d(18), "Abir", "Omar"),
    Task("E2", "Camera lane detection + lane-keeping PD", d(11), d(20), "Adil", "Omar"),
    Task("E5", "Scenario runner, Run A (90 runs)", d(12), d(16), "Omar", "Prithiv"),
    Task("E6", "Methodology draft", d(13), d(21), "Abir", "Omar"),
    Task("E2", "Labelled lane dataset (1,674 frames), tuning", d(17), d(22), "Adil", "Omar"),
    Task("E4", "Curves, moving lead car, oncoming overtakes", d(17), d(23), "Omar", "Abir"),
    Task("E5", "Run B (200 LiDAR runs), Run C camera, noise test", d(20), d(26), "Omar", "Abir, Adil"),
    Task("E5", "City navigation: route planner + follower", d(19), d(28), "Khalid", "Omar"),
    Task("E1", "ROS 2 Lanebot (StVO rules, cluster)", d(10), d(24), "Prithiv", "-"),
    Task("E5", "Port Lanebot ideas: Stanley, lights, pedestrians, YIELD", d(25), date(2026, 12, 2), "Prithiv", "Omar, Khalid"),
    Task("E6", "Innovation section (Section IV)", d(26), date(2026, 12, 3), "Khalid", "Omar"),
    Task("E5", "Final evaluation: Run D/E navigation, city scenarios", date(2026, 12, 1), date(2026, 12, 5), "Omar", "Khalid, Prithiv"),
    Task("E6", "IEEE report merge, slides, demo video", date(2026, 12, 1), date(2026, 12, 6), "Omar", "all"),
    Task("E6", "Rehearsal + final checks", date(2026, 12, 6), date(2026, 12, 7), "all", "-"),
)

MILESTONES = (
    (d(3), "Kick-off"),
    (d(10), "Sprint 1 start"),
    (d(17), "Progress\npresentation"),
    (d(24), "Sprint 1 review"),
    (date(2026, 12, 8), "Final\npresentation"),
)


def draw(out: str) -> None:
    fig, ax = plt.subplots(figsize=(13, 7.2), dpi=170)
    n = len(TASKS)
    for i, t in enumerate(TASKS):
        y = n - 1 - i
        width = (t.end - t.start).days + 1
        ax.barh(y, width, left=mdates.date2num(t.start), height=0.62,
                color=EPIC_COLORS[t.epic], edgecolor="white")
        label = t.owner if t.support == "-" else f"{t.owner} · +{t.support}"
        ax.text(mdates.date2num(t.end) + 1.25, y, label, va="center", fontsize=8.2, color="#2E3440")
    ax.set_yticks(range(n))
    ax.set_yticklabels([f"{t.epic}  {t.name}" for t in reversed(TASKS)], fontsize=8.8)
    for day, label in MILESTONES:
        x = mdates.date2num(day)
        ax.axvline(x, color="#F2B705", lw=1.6, zorder=0)
        ax.text(x, n - 0.2, label, ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#1F2329")
    ax.axvspan(mdates.date2num(d(10)), mdates.date2num(d(24)), color="#F3F4F6", zorder=-1)
    ax.axvspan(mdates.date2num(d(24)), mdates.date2num(date(2026, 12, 8)), color="#FBF6E6", zorder=-1)
    ax.text(mdates.date2num(d(17)), -1.35, "Sprint 1", ha="center", fontsize=9, color="#7A8291")
    ax.text(mdates.date2num(date(2026, 12, 1)), -1.35, "Sprint 2", ha="center", fontsize=9, color="#7A8291")
    ax.set_xlim(mdates.date2num(d(2)), mdates.date2num(date(2026, 12, 14)))
    ax.set_ylim(-1.7, n + 0.9)
    ax.xaxis.set_major_locator(mdates.WeekdayLocator(byweekday=mdates.MO))
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%d %b"))
    ax.grid(axis="x", color="#D9DCE1", lw=0.6)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c in EPIC_COLORS.values()]
    names = ["E1 Simulation", "E2 Lane", "E3 Obstacle", "E4 Avoidance", "E5 Navigation/integration", "E6 Management/docs"]
    ax.legend(handles, names, loc="lower left", ncol=6, fontsize=8, frameon=False, bbox_to_anchor=(0, -0.13))
    ax.set_title("Group 1 project schedule, 3 Nov – 8 Dec 2026 (owner · +support)", loc="left", fontsize=12, fontweight="bold")
    fig.tight_layout()
    fig.savefig(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="schedule_gantt.png")
    draw(ap.parse_args().out)


if __name__ == "__main__":
    main()
