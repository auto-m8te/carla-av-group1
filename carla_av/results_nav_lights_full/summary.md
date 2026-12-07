### Overall

| Scenario | Runs | Success rate | Collisions | Lane RMS err (m) | Lane max err (m) | Reaction dist (m) | Reaction time (s) | Min gap (m) |
|---|---|---|---|---|---|---|---|---|
| route | 30 | 22/30 (73%) | 0 | 0.24 (0.03-2.01) | 1.60 (0.34-10.77) | - | -75.32 (-100.70--56.90) | 39.28 (5.79-56.35) |
| route_obstacle | 30 | 30/30 (100%) | 0 | 0.48 (0.00-0.84) | 2.02 (0.01-3.48) | 11.26 (9.02-13.38) | -44.78 (-126.60-10.55) | 8.76 (5.51-17.82) |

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
| route | - | 0 | 4445 | 46239 | - | 0 |
| route_obstacle | 2.46 (0.25-6.24) | 1468 | 100 | 32447 | - | 0 |

### Navigation

| Scenario | Route length (m) | Junctions passed | Time (s) | Mean speed (m/s) | Red-light violations |
|---|---|---|---|---|---|
| route | 348.85 (256.99-437.88) | 3.87 (2.00-6.00) | 111.44 (47.55-299.95) | 3.61 (1.36-6.61) | 0 |
| route_obstacle | 342.97 (262.48-448.31) | 2.87 (1.00-8.00) | 87.74 (12.20-299.95) | 2.66 (0.58-5.23) | 0 |

### Traffic-rule check

| Scenario | Runs checked | Speeding (s) | Off-road (s) | Near misses | Red lights crossed |
|---|---|---|---|---|---|
| route | 30 | 0.0 | 35.6 | 0 | 0 |
| route_obstacle | 30 | 0.0 | 29.4 | 0 | 0 |
