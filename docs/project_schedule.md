# Group 1 — Project Plan & Schedule

Engineering Teamwork, WS2026/27, SRH Berlin (Prof. A. Laboudi)
Team: Khalid · Abir · Adil · Prithiv · Omar
Period: **3 November – 8 December 2026** (kick-off → final presentation)

![schedule](../report/figures/schedule_gantt.png)

---

## 1. Milestones

| Date | Milestone | Deliverable |
|---|---|---|
| Mon 3 Nov | Kick-off | Brief understood, roles agreed, Trello board with epics E1–E6 |
| Mon 10 Nov | Sprint 1 start | CARLA running for the team, repository, interface contract |
| Mon 17 Nov | Progress presentation | Progress deck, first evaluation results |
| Mon 24 Nov | Sprint 1 review | Lane following + obstacle stop/avoid working; Run B evaluation |
| Mon 1 Dec | Feature freeze | Navigation and Lanebot ideas merged; final evaluation starts |
| Sun 7 Dec | Hand-in ready | IEEE report, slides, demo video, documentation |
| Tue 8 Dec | Final presentation | Live demo / video, Q&A |

## 2. Responsibilities

**Owner** = accountable for the card and its result. **Support** = helps build, test or review.

| Member | Role | Owns | Supports |
|---|---|---|---|
| Prithiv | Simulation & integration, Trello owner | E1 setup, interface contract, ROS 2 Lanebot, port of Lanebot ideas | Run A scenario design, final evaluation |
| Adil | Lane detection & steering | E2 camera lane detection, labelled dataset, Section II literature review | Run C camera evaluation |
| Abir | Obstacle detection (sensors) | E3 LiDAR detection + adjacent-lane check, Section III methodology | E4 decision logic, curve/moving scenarios, Run B |
| Omar | Collision avoidance, testing, documentation | E4 decision logic, scenario runner, all evaluations, report merge (I, V, VI), slides, video | E1 repo/CARLA setup, E2, E3, E5 implementation |
| Khalid | City navigation & innovation | E5 route planner + follower, Section IV innovation | Lanebot port (traffic lights), final navigation evaluation |

Who actually wrote which code and text is recorded in `docs/team_plan.md`, Section 6.

## 3. Week-by-week plan

### Week 0 — 3–9 Nov: Kick-off and planning

| Task | Epic | Owner | Support | Done when |
|---|---|---|---|---|
| Roles, Trello board, epics, Definition of Done | E6 | Prithiv | all | board live, every card has owner + due date |
| Interface contract: `steering_angle`, `obstacle_distance`, `adjacent_lane_clear` | E1 | Prithiv | Omar | agreed in group chat, written in README |
| Literature research (lane detection, LiDAR, decision logic, planning) | E6 | Adil | Abir, Khalid | source list shared |
| CARLA 0.9.16 + Python 3.11 env + GitHub repo | E1 | Prithiv | Omar | `manual_control` runs on the team machine |

### Week 1 — 10–16 Nov: Core modules (Sprint 1)

| Task | Epic | Owner | Support | Done when |
|---|---|---|---|---|
| Stop-or-avoid state machine, stopping distance, emergency stop | E4 | Omar | Abir | unit tests pass, car stops/avoids in CARLA |
| LiDAR obstacle distance, lane corridor, road removal, clustering | E3 | Abir | Omar | distance error < 1 m vs ground truth |
| Camera lane detection (OpenCV) + PD steering | E2 | Adil | Omar | lane found on straight roads |
| Scenario runner + Run A (90 runs, 6 towns) | E5 | Omar | Prithiv | CSVs + summary table |
| Methodology draft | E6 | Abir | Omar | draft in shared report |

### Week 2 — 17–23 Nov: Harder scenarios (Sprint 1)

| Task | Epic | Owner | Support | Done when |
|---|---|---|---|---|
| Progress presentation (17 Nov) | E6 | Omar | all | deck presented |
| Labelled lane dataset (1,674 frames), detector tuning | E2 | Adil | Omar | held-out detection > 90 % |
| Sharp curves, moving lead car, oncoming overtakes | E4 | Omar | Abir | scenarios run without collision |
| Run B (200 LiDAR runs), Run C (camera), noise test | E5 | Omar | Abir, Adil | results tables + plots |
| City navigation: route planner + route follower | E5 | Khalid | Omar | car reaches goal through junctions |
| ROS 2 Lanebot with German traffic rules (parallel track) | E1 | Prithiv | – | runs on Ubuntu, Town04 |

### Week 3 — 24–30 Nov: Integration (Sprint 2)

| Task | Epic | Owner | Support | Done when |
|---|---|---|---|---|
| Sprint 1 review (24 Nov) | E6 | Prithiv | all | board updated, Sprint 2 planned |
| Port Lanebot ideas: Stanley steering, traffic lights, pedestrians, ambulance YIELD, speed limits, cluster | E5 | Prithiv | Omar, Khalid | each idea has unit tests and a CARLA check run |
| Run D: navigation evaluation (60 runs) | E5 | Khalid | Omar | results table |
| Innovation section (Section IV) | E6 | Khalid | Omar | draft in shared report |
| Literature review final | E6 | Adil | Omar | section merged |

### Week 4 — 1–7 Dec: Final evaluation and hand-in (Sprint 2)

| Task | Epic | Owner | Support | Done when |
|---|---|---|---|---|
| Final evaluation: navigation before/after Lanebot ideas, city scenarios (6 towns) | E5 | Omar | Khalid, Prithiv | results in report and slides |
| IEEE report merge (I, V, VI + all sections) | E6 | Omar | all | PDF ready |
| Final slides, demo video | E6 | Omar | all | deck + video ready |
| Rehearsal, timing, Q&A preparation (6–7 Dec) | E6 | all | – | each member knows their slides |

## 4. Communication plan

| Channel | Used for | Rule |
|---|---|---|
| WhatsApp group | daily coordination, blockers | blockers posted the same day; reply within 24 h |
| Trello | tasks and status | one card per task; Done only with evidence (CSV, plot, video, PR) |
| GitHub | code, results, reports | branch + pull request per card; tests must pass before merge |
| Weekly meeting (Mon, in class) | stand-up + planning | each member: done · next · blocked; actions go onto Trello |
| Mid-week check-in (Thu, online, 15 min) | integration status | only blockers and interface changes |

Escalation: if a card is blocked for more than two days, the owner says so in the group and another
member picks up or pairs on it (this is how support was assigned in the plan above).

## 5. Presentation split (8 Dec)

| Part | Slides | Speaker |
|---|---|---|
| Task, team, plan and way of working | intro, team, schedule | Prithiv |
| Lane detection with the camera | E2 | Adil |
| LiDAR obstacle detection | E3 | Abir |
| Decision logic, moving traffic, testing and results | E4, evaluation | Omar |
| City navigation, Lanebot ideas, before/after | E5 | Khalid + Prithiv |
| Limitations, next steps, Q&A | close | Omar (all answer Q&A on their part) |

## 6. Risks and mitigations

| Risk | Impact | Mitigation |
|---|---|---|
| CARLA needs a strong GPU; not every laptop can run it | members blocked | one shared team machine; all logic unit-testable without CARLA |
| Late-joining member (Khalid) | navigation late | navigation scheduled in Week 2–3; Omar supports |
| ROS 2 Lanebot only runs on Ubuntu | cannot merge directly | port its ideas into the Python pipeline, each with tests |
| Renderer crashes on standard maps | evaluation gaps | use layered `_Opt` maps; resumable runs |
| Report written by five people | inconsistent style | one owner merges (Omar); fixed section owners |
