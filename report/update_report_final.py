"""Final report update (8 Dec): new abstract, Lanebot integration (Section IV-G),
Run E/F results (Tables VII-VIII, Fig. 5), discussion, limitations and conclusion.

    python update_report_final.py      # reads figures/prithiv_eval.json, rewrites the report docx
"""
from __future__ import annotations

import json
from copy import deepcopy
from pathlib import Path

from docx import Document
from docx.shared import Inches
from docx.text.paragraph import Paragraph

from build_report import find, insert_after, replace

ROOT = Path(__file__).resolve().parent
DOCX = ROOT / "Group1_IEEE_Report.docx"
W = "{http://schemas.openxmlformats.org/wordprocessingml/2006/main}"


def load() -> dict:
    return json.loads((ROOT / "figures" / "prithiv_eval.json").read_text(encoding="utf-8"))


def route_flips() -> dict:
    """Routes fixed / broken by Stanley steering (Run D vs Run E1, same seeds)."""
    import csv

    def load(name: str) -> dict:
        with (ROOT.parent / "carla_av" / name / "per_run.csv").open(encoding="utf-8") as fh:
            return {(r["town"], r["run"]): r for r in csv.DictReader(fh) if r["scenario"] == "route"}

    before, after = load("results_nav2"), load("results_nav_stanley_full")
    ok = lambda r: r["success"] == "True"  # noqa: E731
    keys = before.keys() & after.keys()
    return {
        "fixed": sum(not ok(before[k]) and ok(after[k]) for k in keys),
        "broke": sum(ok(before[k]) and not ok(after[k]) for k in keys),
        "worst": max(float(after[k]["lane_max_m"]) for k in keys),
    }


def clone_table(template, header: list[str], rows: list[list[str]]):
    tbl = deepcopy(template._tbl)
    trs = tbl.findall(f"{W}tr")
    head_tr, body_tr = trs[0], trs[1]
    for tr in trs:
        tbl.remove(tr)

    def fill(tr_template, values):
        tr = deepcopy(tr_template)
        tcs = tr.findall(f"{W}tc")
        for tc, val in zip(tcs, values):
            ps = tc.findall(f"{W}p")
            for extra in ps[1:]:
                tc.remove(extra)
            p = ps[0]
            runs = p.findall(f"{W}r")
            for extra in runs[1:]:
                p.remove(extra)
            texts = runs[0].findall(f"{W}t")
            for extra in texts[1:]:
                runs[0].remove(extra)
            texts[0].text = val
        return tr

    tbl.append(fill(head_tr, header))
    for r in rows:
        tbl.append(fill(body_tr, r))
    return tbl


def add_after(anchor_el, new_el):
    anchor_el.addnext(new_el)
    return new_el


def para_after(anchor: Paragraph, template: Paragraph, text: str) -> Paragraph:
    return insert_after(anchor, template, text)


def figure_after(anchor: Paragraph, template: Paragraph, image: Path, width: float) -> Paragraph:
    element = deepcopy(template._p)
    for r in element.findall(f"{W}r"):
        element.remove(r)
    anchor._p.addnext(element)
    p = Paragraph(element, anchor._parent)
    p.add_run().add_picture(str(image), width=Inches(width))
    return p


def main() -> None:
    R = load()
    nav, city = R["raw"]["nav"], R.get("city")
    b, s, l = nav["before"], nav["stanley"], nav["lights"]
    doc = Document(str(ROOT / "Group1_IEEE_Report_v1_11Nov.docx"))  # always start from the 11 Nov version

    e_runs = (s["route_runs"] + s["obstacle_runs"]) + (l["route_runs"] + l["obstacle_runs"])
    f_runs = city["pedestrian_crossing"]["runs"] + city["emergency_vehicle"]["runs"]
    f_ok = city["pedestrian_crossing"]["ok"] + city["emergency_vehicle"]["ok"]
    f_coll = city["pedestrian_crossing"]["collisions"] + city["emergency_vehicle"]["collisions"]
    total = 90 + 200 + 18 + 15 + 60 + 30 + e_runs + f_runs

    # ---- abstract ----
    abstract = find(doc, "Abstract—")
    replace(abstract, (
        "Abstract—This paper presents a modular autonomous-driving pipeline for a simulated vehicle in the CARLA "
        "urban driving simulator that follows its lane, detects obstacles with LiDAR, decides whether to stop, follow "
        "or steer around them, and navigates planned routes through junctions. A deterministic state machine combines "
        "a speed-dependent stopping distance with a projected check that the adjacent lane stays free during the "
        "whole manoeuvre, including oncoming traffic. Ideas from a second team prototype, a ROS 2 driver following "
        "German traffic rules, were ported into the pipeline: Stanley path tracking, traffic-light stops, pedestrian "
        "and emergency-vehicle handling, speed-limit compliance and a rule monitor. Across "
        f"{total} seeded CARLA runs in six towns, the final LiDAR evaluation succeeded in 194 of 200 runs with zero "
        f"collisions. On identical navigation seeds, strict route tracking changed from {R['before_strict']} with pure "
        f"pursuit to {R['stanley_strict']} with Stanley steering, and the integrated car with traffic lights reached "
        f"{R['lights_strict']} with {R['lights_violations']} red-light violations and {R['lights_collisions']} collisions. "
        f"Pedestrian-crossing and emergency-vehicle scenarios succeeded in {f_ok} of {f_runs} runs with {f_coll} collisions."
    ), "Abstract—")

    # ---- Section IV-G ----
    f_par = find(doc, "F. Engineering for a simulator")
    g_text = (
        "G. Merging a second prototype instead of discarding it. Prithiv built a separate ROS 2 car (Ubuntu, "
        "Town04 motorway) that follows German traffic rules (StVO). Its node layout could not run on the team's "
        "Windows simulator and its wall-clock timing would break seeded, repeatable runs, so its ideas were ported "
        "one by one, each with unit tests: Stanley steering with curve feed-forward [14] replaces pure pursuit [13] on "
        "routes; red and amber lights place a stop line on the route that the existing stop logic treats as a parked "
        "obstacle; a pedestrian on the road stops the car and blocks overtaking; an approaching ambulance switches the "
        "car into a new YIELD mode (indicator, 0.7 m to the right, half speed); speed limits are kept at 90 %; and a "
        "rule monitor logs speeding, off-road time, near misses and red-light violations. The effect of each idea is "
        "measured on the same seeds as before (Section V, Run E)."
    )
    para_after(f_par, f_par, g_text)

    # ---- Section V: Run E / Run F ----
    flips = route_flips()
    regress = find(doc, "After the detector change")
    run_e = (
        f"Run E repeats the 60 Run D navigation runs with the same seeds, routes and obstacles. Run E1 replaces pure "
        f"pursuit with Stanley steering and still ignores traffic lights, isolating the steering change; Run E2 "
        f"additionally stops at red and amber lights, which is the final integrated car. Strict route success changed "
        f"from {R['before_strict']} (Run D) to {R['stanley_strict']} (E1) and {R['lights_strict']} (E2). Stanley fixed "
        f"{flips['fixed']} routes that pure pursuit had failed by cutting corners, but {flips['broke']} previously "
        f"passing routes now failed: the median per-route maximum offset fell from {b['lane_max_median']:.2f} m to "
        f"{s['lane_max_median']:.2f} m, while the mean rose from {b['lane_max']:.2f} m to {s['lane_max']:.2f} m "
        f"because of a few large excursions during planned lane changes (up to {flips['worst']:.1f} m in Town04). "
        f"Goal arrivals were {R['before_goal']}, {R['stanley_goal']} and {R['lights_goal']}; "
        f"obstacle stops on the route {R['before_obstacle']}, {R['stanley_obstacle']} and {R['lights_obstacle']}. "
        f"Run E2 crossed {R['lights_violations']} red lights. Collisions: {R['before_collisions']}, "
        f"{R['stanley_collisions']} and {R['lights_collisions']} (Table VII, Fig. 5)."
    )
    p1 = para_after(regress, regress, run_e)

    cap_label = find(doc, "TABLE VI(B)")
    cap_title = Paragraph(cap_label._p.getnext(), cap_label._parent)
    template_tbl = doc.tables[7]

    t7_label = para_after(p1, cap_label, "TABLE VII")
    t7_title = para_after(t7_label, cap_title, "NAVIGATION BEFORE AND AFTER THE LANEBOT IDEAS (SAME 6 TOWNS AND SEEDS)")
    rows7 = [
        ["Strict route (≤1.5 m)", R["before_strict"], R["stanley_strict"], R["lights_strict"]],
        ["Reached goal", R["before_goal"], R["stanley_goal"], R["lights_goal"]],
        ["Obstacle stop", R["before_obstacle"], R["stanley_obstacle"], R["lights_obstacle"]],
        ["Median max. offset (m)", f"{b['lane_max_median']:.2f}", f"{s['lane_max_median']:.2f}", f"{l['lane_max_median']:.2f}"],
        ["Mean max. offset (m)", f"{b['lane_max']:.2f}", f"{s['lane_max']:.2f}", f"{l['lane_max']:.2f}"],
        ["Red lights crossed", "not logged", "ignored", R["lights_violations"]],
        ["Collisions", R["before_collisions"], R["stanley_collisions"], R["lights_collisions"]],
    ]
    tbl7 = add_after(t7_title._p, clone_table(template_tbl, ["Metric", "Run D", "E1 Stanley", "E2 + lights"], rows7))

    fig_cap_tpl = find(doc, "Fig. 4.")
    spacer = Paragraph(deepcopy(p1._p), p1._parent)
    tbl7.addnext(spacer._p)
    replace(spacer, "")
    fig = figure_after(spacer, fig_cap_tpl, ROOT / "figures" / "prithiv_before_after.png", 3.3)
    fig_cap = para_after(fig, fig_cap_tpl, "Fig. 5. Navigation before (Run D) and after the Lanebot ideas (Runs E1, E2).")

    ped, amb = city["pedestrian_crossing"], city["emergency_vehicle"]
    run_f = (
        f"Run F evaluates the two scenarios taken from the Lanebot with five seeds per town. "
        f"In pedestrian_crossing a pedestrian crosses 35–55 m ahead; the car succeeded in {ped['ok']}/{ped['runs']} runs "
        f"with {ped['collisions']} collisions. In emergency_vehicle an ambulance with blue lights approaches from 45 m "
        f"behind at 11 m/s; the car yielded and let it pass in {amb['ok']}/{amb['runs']} runs in {amb['towns']} towns "
        f"with {amb['collisions']} collisions (Town10HD has no road long enough for this set-up, so it was skipped). "
        f"The smallest gap to a crossing pedestrian was {ped['min_gap']:.1f} m (Table VIII)."
    )
    p2 = para_after(fig_cap, regress, run_f)
    t8_label = para_after(p2, cap_label, "TABLE VIII")
    t8_title = para_after(t8_label, cap_title, "RUN F: PEDESTRIAN AND EMERGENCY-VEHICLE SCENARIOS")
    fmt = lambda v: "–" if v is None else f"{v:.2f}"  # noqa: E731
    rows8 = [
        ["pedestrian_crossing", f"{ped['ok']}/{ped['runs']}", str(ped["collisions"]), fmt(ped["min_gap"])],
        ["emergency_vehicle", f"{amb['ok']}/{amb['runs']}", str(amb["collisions"]), fmt(amb["min_gap"])],
    ]
    add_after(t8_title._p, clone_table(template_tbl, ["Scenario", "Success", "Collisions", "Min gap (m)"], rows8))

    # ---- discussion ----
    cam = find(doc, "Camera closed-loop success was")
    para_after(cam, cam, (
        "Stanley steering tracks the path at the front axle and adds a curvature feed-forward, so it no longer aims "
        "across the inside of a junction exit the way a pure-pursuit chord does; this is why the typical (median) "
        "deviation fell. Its gain on the cross-track error is, however, too aggressive at the end of planned "
        "parallel-lane changes, where a few routes overshot by several metres; tuning k per manoeuvre, or keeping pure "
        "pursuit for lane changes, is future work. Obeying traffic lights makes routes longer (waiting at red) but "
        "reuses the tested stop logic. The first Run E2 obstacle runs exposed one integration bug: waiting at a red "
        "light was counted as the scenario's obstacle stop because the stop line is reported 4 m further away than the "
        "logged light gap; the check was fixed, unit-tested, and the obstacle runs were repeated."
    ))

    # ---- limitations / conclusion ----
    lim = find(doc, "Run A evaluates the original static-obstacle code.")
    text = lim.text.replace(
        "Junction navigation has no traffic-light or right-of-way handling, and Run D routes contain no other traffic apart from the parked obstacle.",
        "Traffic lights are handled since Run E2, but unsignalled junctions have no right-of-way logic, and route runs contain no other traffic apart from the parked obstacle; mixed traffic was only used in short check runs.",
    ).replace("but does not cover pedestrians, dense mixed traffic", "but does not cover dense mixed traffic")
    replace(lim, text)

    concl = find(doc, "This project implemented lane following")
    para_after(concl, concl, (
        f"Porting the Lanebot ideas gave the car traffic-light, pedestrian and emergency-vehicle behaviour. On the "
        f"same seeds, Stanley steering changed strict route success from {R['before_strict']} to {R['stanley_strict']}, "
        f"and the final integrated car reached {R['lights_strict']} strict routes with {R['lights_violations']} red "
        f"lights crossed and {R['lights_collisions']} collisions. Pedestrian and ambulance scenarios passed "
        f"{f_ok}/{f_runs} runs. In total the system was tested in {total} CARLA runs."
    ))
    fw = find(doc, "Improve low-speed stopping convergence")
    replace(fw, fw.text.replace("reduce pure-pursuit corner cutting at junction exits, add traffic-light and right-of-way handling at junctions",
                                "add right-of-way handling at unsignalled junctions"))

    doc.save(str(DOCX))
    print("updated", DOCX)


if __name__ == "__main__":
    main()
