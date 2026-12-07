# Final presentation — 8 Dec 2026: who says what

Deck: `report/Group1_Final_Presentation.pptx` (28 slides; speaker notes on every slide).
Aim for ~1 minute per slide; if time is short, skip slides 13–14 ("why we chose") and 21 ("not taken over").

| Slides | Topic | Speaker | Key line to land |
|---|---|---|---|
| 1–4 | Title, task, results at a glance, team | Prithiv | "All four parts of the brief work in CARLA, in six towns." |
| 5–6 | Project plan (Gantt), who did what | Prithiv | "Two sprints; every card needed evidence before Done." |
| 7 | Architecture | Prithiv | "Small agreed interfaces let us build modules in parallel." |
| 8 | LiDAR obstacle detection (E3) | Abir | "We only look where the car will actually drive." |
| 9–10 | Decision logic, moving traffic (E4) | Omar | "Stopping distance grows with speed; never overtake something that may move." |
| 11 | Camera lane detection (E2) | Adil | "91 % detection on a held-out drive; Town01 and Town10HD still weak." |
| 12 | City navigation (E5) | Khalid | "Shortest path on the road graph, slower at junctions." |
| 13–14 | Why we chose what | Adil (13), Omar (14) | "Rules we can test, not a black box." |
| 15–17 | Prithiv's Lanebot and what we took | Prithiv | "Ported the ideas, not the ROS nodes, so runs stay repeatable." |
| 18–19 | Stanley steering, traffic lights | Khalid | "A red light becomes a parked obstacle at the stop line." |
| 20–21 | Pedestrians, ambulance, dashboard; not adopted | Prithiv | "New YIELD mode for blue lights." |
| 22–24 | Testing, Run B, before/after | Omar (22–23), Khalid (24) | "Same seeds before and after, so the comparison is fair." |
| 25 | What broke and how we fixed it | Abir | "Every fix came from a failure we saw in CARLA." |
| 26–27 | Status, limitations, future work | Omar | Be honest about the limits. |
| 28 | Questions | all | Each answers questions on their own part. |

Demo: `carla_av\demo.ps1` (needs CARLA running; `.\demo.ps1 city` shows pedestrian + ambulance) or the
recorded reel `report/video/Group1_demo_reel.mp4`. Play the video if the room PC cannot run CARLA.

## Likely questions

| Question | Who | Answer |
|---|---|---|
| Why LiDAR and not only the camera? | Abir | LiDAR measures distance directly (0.3–0.5 m error) and does not depend on light or colour. The camera is used for the lane. |
| Is the steering really from the camera? | Adil | In the main evaluation (Run B) steering uses map waypoints; the camera steering is evaluated separately in Run C (17/18). We say this on the slides. |
| How do you know the car is safe, not just lucky? | Omar | Every run is seeded and logs the sensor output next to the ground truth, so we measure missed and false detections tick by tick. Zero collisions in Run B, and we report all failures. |
| What happens if the adjacent lane closes during an overtake? | Omar | ABORT mode: the car goes back behind the obstacle. Emergency stop below 5 m in any mode. |
| Why not use ROS 2 like Prithiv? | Prithiv | It only runs on Ubuntu and its wall-clock timing breaks repeatable runs; the ideas were ported into our synchronous pipeline with unit tests. |
| What did Stanley steering change? | Khalid | See slide 24: 22/30 routes within 1.5 m vs 18/30 with pure pursuit on the same seeds; it fixed corner cutting but overshoots a few lane changes, so we list tuning as future work. |
| What are the biggest limitations? | Omar | Map geometry in steering and the LiDAR corridor, camera weakness in two towns, no right-of-way at unsignalled junctions, little dense traffic. |
| How did you split the work? | Prithiv | One owner per epic plus a supporter (slide 6); blockers in WhatsApp the same day; Monday meeting and Thursday check-in. |
