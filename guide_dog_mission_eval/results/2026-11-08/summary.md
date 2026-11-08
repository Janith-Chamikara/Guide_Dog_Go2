# Mission evaluation

9 runs in 3 worlds. A run succeeds when the FSM reaches ARRIVE within 1 m of the destination and the robot has not fallen over. Times are sim seconds from the mission start (PATROL); the medians are over the successful runs.

| World | Arrived | Outcomes | Detected (s) | Align (s) | Greet (s) | Guide (s) | Total (s) | End error (m) | Passed Sophie at (m) | Min clearance (m) | AMCL max error (m) | Max tilt (°) | Real-time factor | Perception CPU (%) |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| room_human_aligned | 3/3 | – | 0.10 | 0.00 | 6.40 | 37.7 | 44.3 | 0.28 | 1.36 | 1.40 | 0.22 | 15.2 | 0.48 | 163 |
| depot | 3/3 | – | 0.00 | 0.00 | 5.30 | 39.4 | 44.7 | 0.29 | 1.42 | 1.22 | 0.16 | 15.7 | 0.50 | 159 |
| hospital | 3/3 | – | 0.10 | 0.00 | 3.60 | 34.4 | 38.1 | 0.22 | 1.46 | 1.30 | 0.14 | 11.2 | 0.37 | 132 |

Per run: `runs.csv`. Paths: `paths.png`. Time in each state: `phase_times.png`.
