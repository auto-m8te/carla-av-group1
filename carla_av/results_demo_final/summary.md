### Overall

| Scenario | Runs | Success rate | Collisions | Lane RMS err (m) | Lane max err (m) | Reaction dist (m) | Reaction time (s) | Min gap (m) |
|---|---|---|---|---|---|---|---|---|
| obstacle_avoid | 1 | 1/1 (100%) | 0 | 0.03 | 0.30 | 24.15 | 4.55 | 10.37 |
| oncoming_overtake | 1 | 1/1 (100%) | 0 | 0.03 | 0.30 | 32.78 | 1.45 | 9.05 |
| route_obstacle | 1 | 1/1 (100%) | 0 | 0.45 | 1.19 | - | -8.45 | 9.21 |
| pedestrian_crossing | 1 | 1/1 (100%) | 0 | 0.00 | 0.00 | 14.47 | 0.00 | 9.97 |
| emergency_vehicle | 1 | 1/1 (100%) | 0 | 0.25 | 0.38 | - | -22.05 | 20.80 |

### Per town

| Town | obstacle_avoid | oncoming_overtake | route_obstacle | pedestrian_crossing | emergency_vehicle | Collisions |
|---|---|---|---|---|---|---|
| Town01 | - | 1/1 | 1/1 | - | - | 0 |
| Town03_Opt | - | - | - | 1/1 | 1/1 | 0 |
| Town04 | 1/1 | - | - | - | - | 0 |

### Obstacle detection vs ground truth

| Scenario | Distance MAE (m) | Missed ticks | False-alarm ticks | Adjacent-lane disagree ticks | Lane conf (mean) | Lane lost ticks |
|---|---|---|---|---|---|---|
| obstacle_avoid | 0.43 | 4 | 0 | 19 | - | 0 |
| oncoming_overtake | 0.22 | 3 | 0 | 48 | - | 0 |
| route_obstacle | 4.60 | 71 | 0 | 250 | - | 0 |
| pedestrian_crossing | 0.43 | 0 | 2 | 163 | - | 0 |
| emergency_vehicle | 0.96 | 64 | 3 | 120 | - | 0 |

### Navigation

| Scenario | Route length (m) | Junctions passed | Time (s) | Mean speed (m/s) | Red-light violations |
|---|---|---|---|---|---|
| route_obstacle | 297.91 | 1.00 | 23.10 | 3.35 | 0 |

### Traffic-rule check

| Scenario | Runs checked | Speeding (s) | Off-road (s) | Near misses | Red lights crossed |
|---|---|---|---|---|---|
| obstacle_avoid | 1 | 0.0 | 0.0 | 0 | - |
| oncoming_overtake | 1 | 0.0 | 0.0 | 0 | - |
| route_obstacle | 1 | 0.0 | 0.0 | 0 | 0 |
| pedestrian_crossing | 1 | 0.0 | 0.0 | 0 | - |
| emergency_vehicle | 1 | 0.0 | 0.0 | 0 | - |
