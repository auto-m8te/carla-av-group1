### Overall

| Scenario | Runs | Success rate | Collisions | Lane RMS err (m) | Lane max err (m) | Reaction dist (m) | Reaction time (s) | Min gap (m) |
|---|---|---|---|---|---|---|---|---|
| pedestrian_crossing | 30 | 30/30 (100%) | 0 | 0.02 (0.00-0.11) | 0.05 (0.00-0.30) | 13.40 (9.91-14.65) | 0.12 (0.00-1.20) | 9.04 (6.35-10.83) |
| emergency_vehicle | 25 | 25/25 (100%) | 0 | 0.13 (0.00-0.67) | 0.38 (0.00-1.92) | - | -19.01 (-22.85--15.25) | 16.44 (1.54-21.25) |

### Per town

| Town | pedestrian_crossing | emergency_vehicle | Collisions |
|---|---|---|---|
| Town01 | 5/5 | 5/5 | 0 |
| Town02_Opt | 5/5 | 5/5 | 0 |
| Town03_Opt | 5/5 | 5/5 | 0 |
| Town04 | 5/5 | 5/5 | 0 |
| Town05_Opt | 5/5 | 5/5 | 0 |
| Town10HD | 5/5 | - | 0 |

### Obstacle detection vs ground truth

| Scenario | Distance MAE (m) | Missed ticks | False-alarm ticks | Adjacent-lane disagree ticks | Lane conf (mean) | Lane lost ticks |
|---|---|---|---|---|---|---|
| pedestrian_crossing | 0.44 (0.10-1.62) | 3 | 70 | 2986 | - | 0 |
| emergency_vehicle | 3.67 (0.36-20.37) | 573 | 66 | 2171 | - | 0 |

### Traffic-rule check

| Scenario | Runs checked | Speeding (s) | Off-road (s) | Near misses | Red lights crossed |
|---|---|---|---|---|---|
| pedestrian_crossing | 30 | 0.0 | 0.0 | 0 | - |
| emergency_vehicle | 25 | 0.0 | 0.0 | 0 | - |
