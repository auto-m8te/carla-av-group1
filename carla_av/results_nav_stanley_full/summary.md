### Overall

| Scenario | Runs | Success rate | Collisions | Lane RMS err (m) | Lane max err (m) | Reaction dist (m) | Reaction time (s) | Min gap (m) |
|---|---|---|---|---|---|---|---|---|
| route | 30 | 22/30 (73%) | 0 | 0.30 (0.04-2.01) | 1.59 (0.35-10.77) | 10.88 | 4.45 | 17.72 (5.84-29.59) |
| route_obstacle | 30 | 30/30 (100%) | 0 | 0.49 (0.00-0.84) | 2.03 (0.03-3.48) | 11.58 (8.50-21.75) | 6.71 (0.00-10.55) | 8.67 (5.66-17.91) |

### Per town

| Town | route | route_obstacle | Collisions |
|---|---|---|---|
| Town01 | 5/5 | 5/5 | 0 |
| Town02_Opt | 3/5 | 5/5 | 0 |
| Town03_Opt | 5/5 | 5/5 | 0 |
| Town04 | 3/5 | 5/5 | 0 |
| Town05_Opt | 2/5 | 5/5 | 0 |
| Town10HD | 4/5 | 5/5 | 0 |

### Obstacle detection vs ground truth

| Scenario | Distance MAE (m) | Missed ticks | False-alarm ticks | Adjacent-lane disagree ticks | Lane conf (mean) | Lane lost ticks |
|---|---|---|---|---|---|---|
| route | - | 0 | 556 | 12514 | - | 0 |
| route_obstacle | 2.57 (0.30-6.29) | 936 | 79 | 7777 | - | 0 |

### Navigation

| Scenario | Route length (m) | Junctions passed | Time (s) | Mean speed (m/s) | Red-light violations |
|---|---|---|---|---|---|
| route | 348.85 (256.99-437.88) | 3.87 (2.00-6.00) | 58.59 (42.95-90.00) | 5.84 (4.53-7.19) | - |
| route_obstacle | 342.97 (262.48-448.31) | 2.87 (1.00-8.00) | 40.10 (12.20-90.00) | 4.73 (1.92-5.74) | - |

### Traffic-rule check

| Scenario | Runs checked | Speeding (s) | Off-road (s) | Near misses | Red lights crossed |
|---|---|---|---|---|---|
| route | 30 | 0.0 | 35.0 | 0 | - |
| route_obstacle | 30 | 0.0 | 29.2 | 0 | - |
