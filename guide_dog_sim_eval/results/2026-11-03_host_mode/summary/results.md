# Simulation results

65 runs, tracker variants: full, host_mode. MOTA, IDF1, recall, precision and detection numbers in %; pooled over runs.

## Overall (all people)

| variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| full | 65 | 171987 | 29.8 | 0.09 | 51.2 | 86.2 | 60.6 | 4.86 | 1.27 | 344 | 13 | 0.24 | 57.1 | 23.61 | 3.45 | 85.7 | 60.4 |
| host_mode | 65 | 171987 | 29.9 | 0.09 | 51.3 | 86.3 | 60.6 | 4.70 | 1.27 | 345 | 13 | 0.28 | 57.7 | 40.06 | 3.53 | 85.9 | 60.5 |

## Host mission WATCH, replayed on the tracks

Visitors: people the engage rules pick with perfect tracking; recall: the share of them the tracker gets engaged, overall and by the rule that picks them (walked up and stopped, coming towards the robot, stopped further away). Checks: track IDs that qualify (a turn and a camera check), false: with nobody within 1 m, repeat: a person engaged again under a new track ID; per minute. Latency: median s after the perfect-tracking engagement. See watch.py.

| variant | watch_visitors | watch_visitor_recall | watch_recall_stopped | watch_recall_coming | watch_recall_far_stop | watch_checks_per_min | watch_false_per_min | watch_repeat_per_min | watch_latency_s |
|---|---|---|---|---|---|---|---|---|---|
| full | 281 | 85.8 | 95.3 | 96.8 | 75.7 | 2.99 | 0.12 | 0.88 | 0.20 |
| host_mode | 281 | 86.1 | 95.3 | 96.8 | 76.4 | 3.00 | 0.09 | 0.86 | 0.10 |

## Overall (walking people)

| variant | runs | gt | recall | motp | idsw_per_min | mt | ml | frag | vel_rmse |
|---|---|---|---|---|---|---|---|---|---|
| full | 65 | 67253 | 87.3 | 0.10 | 4.13 | 307 | 4 | 570 | 0.24 |
| host_mode | 65 | 67253 | 87.4 | 0.10 | 3.98 | 308 | 4 | 575 | 0.28 |

## Overall (standing people)

| variant | runs | gt | recall | motp | idsw_per_min | mt | ml | frag | vel_rmse |
|---|---|---|---|---|---|---|---|---|---|
| full | 65 | 104734 | 85.5 | 0.09 | 2.26 | 250 | 25 | 248 | - |
| host_mode | 65 | 104734 | 85.6 | 0.09 | 2.30 | 254 | 23 | 249 | - |

## Overall (upper_visible people)

| variant | runs | gt | recall | motp | idsw_per_min | mt | ml | frag | vel_rmse |
|---|---|---|---|---|---|---|---|---|---|
| full | 65 | 161217 | 90.3 | 0.09 | 4.83 | 368 | 7 | 695 | 0.23 |
| host_mode | 65 | 161217 | 90.4 | 0.09 | 4.68 | 369 | 7 | 706 | 0.28 |

## Overall (partly_hidden people)

| variant | runs | gt | recall | motp | idsw_per_min | mt | ml | frag | vel_rmse |
|---|---|---|---|---|---|---|---|---|---|
| full | 65 | 10770 | 24.4 | 0.15 | 1.25 | 28 | 30 | 213 | 0.42 |
| host_mode | 65 | 10770 | 24.4 | 0.15 | 1.18 | 28 | 29 | 211 | 0.43 |

## host_mode vs full, paired

host_mode - full over the same 65 runs; 95 % interval from a paired bootstrap over runs (percentage points for %).

| measure | full | host_mode | difference | 95 % interval |
|---|---|---|---|---|
| recall | 86.2 | 86.3 | +0.10 | [-0.03, +0.25] |
| precision | 60.6 | 60.6 | +0.04 | [-0.07, +0.15] |
| mota | 29.8 | 29.9 | +0.14 | [-0.13, +0.42] |
| idf1 | 51.2 | 51.3 | +0.08 | [-0.39, +0.61] |
| idsw_per_min | 4.86 | 4.70 | -0.16 | [-0.30, -0.04] |
| false_tracks_per_min | 3.45 | 3.53 | +0.08 | [-0.06, +0.25] |
| false_moving_per_min | 23.61 | 40.06 | +16.45 | [+8.07, +26.47] |
| vel_rmse | 0.24 | 0.28 | +0.04 | [+0.03, +0.05] |
| id_kept_occl | 57.1 | 57.7 | +0.51 | [-2.48, +3.53] |
| det_recall | 85.7 | 85.9 | +0.19 | [+0.05, +0.39] |
| watch_visitor_recall | 85.8 | 86.1 | +0.36 | [+0.00, +1.16] |
| watch_recall_stopped | 95.3 | 95.3 | +0.00 | [+0.00, +0.00] |
| watch_recall_coming | 96.8 | 96.8 | +0.00 | [+0.00, +0.00] |
| watch_recall_far_stop | 75.7 | 76.4 | +0.69 | [+0.00, +2.38] |
| watch_checks_per_min | 2.99 | 3.00 | +0.01 | [-0.10, +0.14] |
| watch_false_per_min | 0.12 | 0.09 | -0.02 | [-0.08, +0.03] |
| watch_repeat_per_min | 0.88 | 0.86 | -0.02 | [-0.07, +0.05] |

## By family

| family | variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| bld_aws_bookstore | full | 1 | 3237 | -15.8 | 0.16 | 19.1 | 20.0 | 35.9 | 1.54 | 0.99 | 0 | 2 | 0.41 | 0.0 | 0.00 | 1.03 | 20.7 | 37.1 |
| bld_aws_bookstore | host_mode | 1 | 3237 | -15.7 | 0.16 | 19.2 | 20.0 | 36.0 | 1.54 | 0.99 | 0 | 2 | 0.43 | 0.0 | 0.77 | 1.03 | 20.5 | 36.7 |
| bld_aws_hospital | full | 1 | 3322 | 89.4 | 0.10 | 82.9 | 95.5 | 94.1 | 2.05 | 0.17 | 8 | 0 | 0.19 | - | 0.77 | 0.51 | 95.3 | 94.4 |
| bld_aws_hospital | host_mode | 1 | 3322 | 90.2 | 0.10 | 76.0 | 95.7 | 94.8 | 2.05 | 0.15 | 8 | 0 | 0.24 | - | 5.38 | 0.51 | 95.3 | 94.8 |
| bld_aws_small_house | full | 1 | 2684 | 0.8 | 0.07 | 39.6 | 94.4 | 50.3 | 5.13 | 2.14 | 3 | 0 | 0.18 | 50.0 | 58.67 | 7.69 | 93.7 | 49.9 |
| bld_aws_small_house | host_mode | 1 | 2684 | -2.1 | 0.07 | 35.0 | 94.5 | 49.6 | 5.13 | 2.21 | 3 | 0 | 0.23 | 66.7 | 168.41 | 7.69 | 93.7 | 49.2 |
| bld_aws_small_warehouse | full | 1 | 4121 | 45.5 | 0.09 | 49.0 | 93.4 | 66.3 | 10.26 | 1.67 | 8 | 0 | 0.21 | 50.0 | 152.97 | 4.62 | 93.3 | 68.2 |
| bld_aws_small_warehouse | host_mode | 1 | 4121 | 47.3 | 0.09 | 49.4 | 95.5 | 66.7 | 10.26 | 1.68 | 9 | 0 | 0.26 | 50.0 | 354.92 | 5.13 | 96.5 | 68.5 |
| bld_clearpath_office | full | 1 | 6947 | 96.7 | 0.09 | 78.3 | 97.8 | 99.0 | 6.67 | 0.06 | 16 | 0 | 0.19 | 80.0 | 5.13 | 1.03 | 97.0 | 99.9 |
| bld_clearpath_office | host_mode | 1 | 6947 | 96.5 | 0.09 | 78.7 | 97.8 | 98.9 | 6.15 | 0.06 | 16 | 0 | 0.24 | 80.0 | 4.97 | 1.03 | 97.0 | 99.9 |
| bld_distribution_warehouse | full | 1 | 5453 | 99.2 | 0.10 | 79.3 | 99.9 | 99.6 | 7.18 | 0.02 | 13 | 0 | 0.12 | - | 0.21 | 0.00 | 99.0 | 100.0 |
| bld_distribution_warehouse | host_mode | 1 | 5453 | 99.2 | 0.10 | 79.3 | 99.9 | 99.6 | 7.18 | 0.02 | 13 | 0 | 0.20 | - | 0.21 | 0.00 | 99.0 | 100.0 |
| bld_fuel_cafe | full | 1 | 3699 | 34.7 | 0.10 | 48.0 | 96.7 | 61.1 | 8.21 | 1.95 | 9 | 0 | 0.15 | 0.0 | 188.36 | 5.64 | 96.2 | 60.9 |
| bld_fuel_cafe | host_mode | 1 | 3699 | 34.9 | 0.10 | 48.0 | 96.9 | 61.2 | 8.21 | 1.95 | 9 | 0 | 0.21 | 50.0 | 283.69 | 5.64 | 96.3 | 61.2 |
| bld_iscas_museum | full | 1 | 2068 | 23.4 | 0.08 | 47.2 | 85.3 | 58.2 | 6.67 | 1.08 | 2 | 0 | 0.35 | 50.0 | 79.85 | 4.62 | 85.4 | 59.6 |
| bld_iscas_museum | host_mode | 1 | 2068 | 27.3 | 0.08 | 47.4 | 87.8 | 59.4 | 5.13 | 1.06 | 2 | 0 | 0.32 | 50.0 | 157.49 | 4.10 | 86.2 | 59.7 |
| bld_kitchen_dining | full | 1 | 733 | -416.4 | 0.12 | 20.8 | 90.7 | 15.2 | 1.03 | 3.18 | 3 | 0 | 0.37 | - | 0.00 | 2.05 | 83.5 | 14.3 |
| bld_kitchen_dining | host_mode | 1 | 733 | -416.5 | 0.12 | 20.8 | 90.9 | 15.2 | 1.03 | 3.18 | 3 | 0 | 0.39 | - | 0.05 | 2.05 | 83.5 | 14.3 |
| bld_pal_home | full | 1 | 2344 | -14.2 | 0.10 | 43.0 | 85.8 | 46.3 | 5.64 | 1.99 | 3 | 0 | 0.23 | 0.0 | 1.69 | 1.03 | 85.3 | 46.5 |
| bld_pal_home | host_mode | 1 | 2344 | -14.5 | 0.10 | 44.4 | 85.5 | 46.2 | 5.13 | 2.00 | 2 | 0 | 0.25 | 0.0 | 2.05 | 1.03 | 85.3 | 46.5 |
| bld_pal_office | full | 1 | 346 | 97.1 | 0.08 | 80.2 | 98.6 | 98.8 | 0.51 | 0.00 | 1 | 0 | 0.16 | - | 0.00 | 0.00 | 98.3 | 100.0 |
| bld_pal_office | host_mode | 1 | 346 | 96.5 | 0.08 | 79.9 | 98.6 | 98.3 | 0.51 | 0.01 | 1 | 0 | 0.22 | - | 0.00 | 0.00 | 98.3 | 100.0 |
| bld_pal_small_office | full | 1 | 1515 | -163.6 | 0.10 | 25.7 | 89.1 | 26.1 | 2.56 | 3.27 | 3 | 0 | 0.23 | 66.7 | 3.69 | 7.18 | 87.5 | 25.9 |
| bld_pal_small_office | host_mode | 1 | 1515 | -165.4 | 0.10 | 25.6 | 89.1 | 26.0 | 2.56 | 3.29 | 3 | 0 | 0.27 | 66.7 | 3.90 | 6.67 | 87.5 | 25.9 |
| bld_rmf_airport_terminal | full | 1 | 1821 | 67.8 | 0.07 | 57.1 | 92.6 | 79.0 | 1.54 | 0.38 | 4 | 0 | 0.16 | - | 0.05 | 1.03 | 89.2 | 78.5 |
| bld_rmf_airport_terminal | host_mode | 1 | 1821 | 67.8 | 0.07 | 57.1 | 92.6 | 79.0 | 1.54 | 0.38 | 4 | 0 | 0.22 | - | 0.15 | 1.03 | 89.2 | 78.5 |
| bld_rmf_clinic | full | 1 | 6540 | 91.8 | 0.08 | 67.2 | 93.4 | 98.7 | 12.31 | 0.07 | 13 | 0 | 0.51 | 100.0 | 2.56 | 0.00 | 92.8 | 100.0 |
| bld_rmf_clinic | host_mode | 1 | 6540 | 92.2 | 0.08 | 67.2 | 93.7 | 98.8 | 11.79 | 0.06 | 13 | 0 | 0.51 | 100.0 | 0.77 | 0.00 | 93.2 | 100.0 |
| bld_rmf_hotel | full | 1 | 4064 | 83.8 | 0.08 | 82.5 | 92.6 | 91.5 | 4.62 | 0.30 | 9 | 0 | 0.28 | 50.0 | 0.72 | 1.03 | 92.2 | 92.0 |
| bld_rmf_hotel | host_mode | 1 | 4064 | 83.4 | 0.08 | 81.5 | 92.1 | 91.6 | 5.13 | 0.29 | 9 | 0 | 0.32 | 50.0 | 2.05 | 1.03 | 91.4 | 92.0 |
| bld_rmf_office | full | 1 | 747 | -228.8 | 0.11 | 14.6 | 56.8 | 16.6 | 4.10 | 1.82 | 0 | 0 | 0.27 | 0.0 | 8.77 | 5.13 | 57.2 | 16.5 |
| bld_rmf_office | host_mode | 1 | 747 | -230.4 | 0.11 | 14.3 | 55.8 | 16.4 | 4.10 | 1.82 | 0 | 0 | 0.29 | 0.0 | 9.33 | 5.13 | 57.2 | 16.5 |
| bld_tb3_house | full | 1 | 1034 | -97.5 | 0.10 | 15.3 | 19.3 | 14.2 | 0.51 | 1.03 | 1 | 1 | 0.46 | 100.0 | 0.46 | 1.03 | 21.2 | 15.7 |
| bld_tb3_house | host_mode | 1 | 1034 | -98.1 | 0.11 | 15.1 | 19.2 | 14.1 | 0.51 | 1.04 | 1 | 1 | 0.48 | 100.0 | 0.41 | 1.03 | 21.2 | 15.7 |
| bld_willow_garage | full | 1 | 2677 | 90.2 | 0.09 | 77.8 | 92.8 | 97.8 | 5.64 | 0.05 | 13 | 0 | 0.22 | - | 0.46 | 0.00 | 92.9 | 100.0 |
| bld_willow_garage | host_mode | 1 | 2677 | 90.2 | 0.09 | 77.8 | 92.8 | 97.7 | 5.64 | 0.05 | 13 | 0 | 0.27 | - | 0.46 | 0.00 | 92.9 | 100.0 |
| cafeteria | full | 5 | 9629 | -186.2 | 0.11 | 22.1 | 69.4 | 21.4 | 2.87 | 4.20 | 9 | 2 | 0.26 | 25.0 | 9.18 | 7.49 | 69.0 | 20.5 |
| cafeteria | host_mode | 5 | 9629 | -185.8 | 0.11 | 23.2 | 69.9 | 21.5 | 2.56 | 4.20 | 9 | 2 | 0.28 | 25.0 | 28.36 | 8.41 | 69.5 | 20.7 |
| classroom | full | 5 | 6749 | -3.4 | 0.09 | 32.3 | 62.1 | 48.8 | 2.77 | 0.75 | 5 | 1 | 0.31 | 33.3 | 2.03 | 2.87 | 61.7 | 47.2 |
| classroom | host_mode | 5 | 6749 | -2.4 | 0.09 | 36.4 | 62.0 | 49.2 | 2.56 | 0.74 | 5 | 1 | 0.33 | 33.3 | 6.59 | 3.18 | 61.7 | 47.8 |
| corridor | full | 5 | 14051 | 32.2 | 0.09 | 64.3 | 83.1 | 62.1 | 3.79 | 1.22 | 26 | 2 | 0.26 | 64.7 | 3.26 | 2.87 | 83.0 | 63.3 |
| corridor | host_mode | 5 | 14051 | 32.4 | 0.09 | 64.2 | 83.3 | 62.2 | 3.69 | 1.22 | 26 | 2 | 0.30 | 64.7 | 2.93 | 2.87 | 83.2 | 63.4 |
| depot | full | 1 | 970 | 35.3 | 0.08 | 71.7 | 98.9 | 60.9 | 0.51 | 0.53 | 5 | 0 | 0.17 | 0.0 | 243.28 | 3.08 | 97.1 | 60.1 |
| depot | host_mode | 1 | 970 | 30.0 | 0.08 | 70.5 | 98.6 | 59.0 | 1.03 | 0.57 | 5 | 0 | 0.25 | 0.0 | 268.77 | 2.56 | 97.1 | 58.9 |
| floor15 | full | 1 | 812 | 93.5 | 0.10 | 62.3 | 97.7 | 96.7 | 3.59 | 0.02 | 6 | 0 | 0.22 | 100.0 | 0.00 | 0.51 | 91.0 | 100.0 |
| floor15 | host_mode | 1 | 812 | 90.6 | 0.10 | 61.6 | 96.9 | 94.6 | 3.08 | 0.04 | 6 | 0 | 0.27 | 100.0 | 0.00 | 0.51 | 91.0 | 100.0 |
| lab | full | 5 | 13440 | 55.9 | 0.09 | 52.2 | 86.4 | 74.1 | 5.44 | 0.69 | 16 | 0 | 0.24 | 51.4 | 1.98 | 1.85 | 85.7 | 74.4 |
| lab | host_mode | 5 | 13440 | 56.2 | 0.09 | 51.7 | 86.2 | 74.4 | 5.23 | 0.68 | 16 | 0 | 0.28 | 51.4 | 5.85 | 1.85 | 85.7 | 74.5 |
| library | full | 5 | 13365 | 21.2 | 0.10 | 43.6 | 83.9 | 57.4 | 6.15 | 1.42 | 20 | 0 | 0.26 | 73.7 | 12.49 | 5.85 | 82.6 | 57.1 |
| library | host_mode | 5 | 13365 | 21.8 | 0.09 | 43.9 | 84.1 | 57.6 | 5.44 | 1.41 | 20 | 0 | 0.30 | 73.7 | 22.94 | 6.05 | 83.0 | 57.2 |
| lobby | full | 5 | 23591 | 59.1 | 0.09 | 59.4 | 89.0 | 75.1 | 9.23 | 1.19 | 48 | 0 | 0.21 | 53.3 | 3.46 | 4.10 | 88.6 | 75.8 |
| lobby | host_mode | 5 | 23591 | 59.2 | 0.09 | 60.0 | 89.0 | 75.2 | 8.82 | 1.19 | 49 | 0 | 0.25 | 50.0 | 6.84 | 4.21 | 88.7 | 75.9 |
| open_office | full | 5 | 15236 | 29.0 | 0.09 | 42.8 | 89.6 | 59.8 | 6.87 | 1.57 | 31 | 1 | 0.22 | 76.9 | 3.71 | 6.56 | 89.4 | 58.4 |
| open_office | host_mode | 5 | 15236 | 29.6 | 0.09 | 42.8 | 89.6 | 60.1 | 7.08 | 1.55 | 31 | 1 | 0.27 | 73.1 | 8.44 | 6.56 | 89.5 | 58.6 |
| retail | full | 5 | 6776 | 28.0 | 0.10 | 51.9 | 94.5 | 58.9 | 3.18 | 0.76 | 22 | 2 | 0.30 | 66.7 | 0.75 | 1.85 | 94.1 | 59.5 |
| retail | host_mode | 5 | 6776 | 26.5 | 0.10 | 51.3 | 94.5 | 58.3 | 3.28 | 0.78 | 22 | 2 | 0.33 | 66.7 | 1.25 | 1.74 | 94.1 | 58.7 |
| warehouse | full | 5 | 14016 | 72.0 | 0.09 | 66.2 | 94.7 | 80.9 | 4.82 | 0.54 | 47 | 2 | 0.22 | 57.1 | 120.51 | 1.95 | 94.8 | 82.0 |
| warehouse | host_mode | 5 | 14016 | 71.8 | 0.09 | 66.0 | 94.7 | 80.8 | 4.92 | 0.54 | 47 | 2 | 0.27 | 64.3 | 184.84 | 1.74 | 94.8 | 82.1 |

## By robot_mode

Each level has different worlds (layout, crowd, robot path), so this table mixes the factor with everything else; variants within a row are comparable (same clouds). For the factor itself, run a controlled sweep (run_batch --loc-error sweep).

| robot_mode | variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| static | full | 17 | 45307 | 14.3 | 0.10 | 51.9 | 76.0 | 55.3 | 3.38 | 1.40 | 66 | 9 | 0.22 | 57.1 | 1.13 | 1.24 | 75.9 | 55.5 |
| static | host_mode | 17 | 45307 | 14.5 | 0.10 | 52.8 | 76.1 | 55.4 | 3.20 | 1.40 | 66 | 9 | 0.26 | 57.1 | 0.84 | 1.12 | 76.0 | 55.6 |
| rotate | full | 16 | 41461 | 68.0 | 0.10 | 61.8 | 89.8 | 80.8 | 5.00 | 0.47 | 105 | 3 | 0.26 | 67.5 | 30.03 | 1.22 | 89.5 | 81.7 |
| rotate | host_mode | 16 | 41461 | 68.0 | 0.10 | 61.7 | 89.9 | 80.7 | 4.90 | 0.48 | 106 | 3 | 0.30 | 65.0 | 54.55 | 1.19 | 90.0 | 81.7 |
| patrol | full | 16 | 35798 | -3.2 | 0.10 | 43.1 | 88.1 | 49.2 | 5.00 | 1.74 | 87 | 0 | 0.21 | 53.6 | 32.37 | 5.42 | 87.6 | 48.6 |
| patrol | host_mode | 16 | 35798 | -3.0 | 0.10 | 43.3 | 88.3 | 49.3 | 4.74 | 1.74 | 87 | 0 | 0.26 | 57.1 | 46.44 | 5.48 | 87.8 | 48.6 |
| guide | full | 16 | 49421 | 35.8 | 0.08 | 49.5 | 91.2 | 62.4 | 6.15 | 1.45 | 86 | 1 | 0.26 | 54.2 | 32.31 | 6.06 | 90.2 | 61.7 |
| guide | host_mode | 16 | 49421 | 35.9 | 0.08 | 49.0 | 91.3 | 62.4 | 6.06 | 1.45 | 86 | 1 | 0.30 | 54.2 | 60.88 | 6.47 | 90.2 | 61.8 |

## By density

Each level has different worlds (layout, crowd, robot path), so this table mixes the factor with everything else; variants within a row are comparable (same clouds). For the factor itself, run a controlled sweep (run_batch --loc-error sweep).

| density | variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| low | full | 23 | 31815 | -32.0 | 0.09 | 36.1 | 84.1 | 42.1 | 3.21 | 1.37 | 59 | 2 | 0.26 | 52.2 | 20.72 | 3.48 | 83.2 | 41.2 |
| low | host_mode | 23 | 31815 | -32.0 | 0.09 | 36.9 | 84.2 | 42.1 | 2.88 | 1.37 | 59 | 2 | 0.29 | 54.3 | 34.10 | 3.57 | 83.4 | 41.2 |
| medium | full | 21 | 60600 | 40.7 | 0.09 | 52.9 | 88.7 | 65.1 | 5.84 | 1.17 | 128 | 2 | 0.22 | 61.0 | 20.15 | 3.76 | 88.5 | 65.2 |
| medium | host_mode | 21 | 60600 | 41.0 | 0.09 | 52.7 | 88.8 | 65.2 | 5.76 | 1.17 | 128 | 2 | 0.27 | 61.0 | 34.47 | 3.86 | 88.6 | 65.4 |
| high | full | 21 | 79572 | 46.1 | 0.09 | 57.9 | 85.2 | 68.7 | 5.69 | 1.25 | 157 | 9 | 0.25 | 55.9 | 30.23 | 3.10 | 84.6 | 69.0 |
| high | host_mode | 21 | 79572 | 46.2 | 0.09 | 57.8 | 85.3 | 68.8 | 5.64 | 1.25 | 158 | 9 | 0.29 | 55.9 | 52.19 | 3.15 | 84.8 | 69.1 |

## By loc_error

Each level has different worlds (layout, crowd, robot path), so this table mixes the factor with everything else; variants within a row are comparable (same clouds). For the factor itself, run a controlled sweep (run_batch --loc-error sweep).

| loc_error | variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| none | full | 17 | 48425 | 1.9 | 0.10 | 47.4 | 82.0 | 50.7 | 4.19 | 1.94 | 79 | 5 | 0.23 | 56.2 | 5.92 | 4.37 | 81.4 | 49.9 |
| none | host_mode | 17 | 48425 | 2.3 | 0.10 | 48.2 | 82.2 | 50.8 | 3.80 | 1.94 | 79 | 5 | 0.27 | 58.3 | 13.59 | 4.65 | 81.6 | 50.1 |
| low | full | 16 | 39669 | 31.8 | 0.09 | 51.1 | 88.8 | 61.1 | 4.39 | 1.20 | 82 | 2 | 0.23 | 63.0 | 33.74 | 3.62 | 88.5 | 60.6 |
| low | host_mode | 16 | 39669 | 32.0 | 0.09 | 50.8 | 88.7 | 61.2 | 4.33 | 1.19 | 82 | 2 | 0.27 | 63.0 | 56.30 | 3.53 | 88.5 | 60.7 |
| medium | full | 16 | 31709 | 38.5 | 0.09 | 54.5 | 85.3 | 64.8 | 3.59 | 0.79 | 83 | 6 | 0.25 | 63.9 | 25.03 | 2.66 | 84.9 | 65.0 |
| medium | host_mode | 16 | 31709 | 37.9 | 0.09 | 53.1 | 85.2 | 64.5 | 3.59 | 0.80 | 83 | 6 | 0.29 | 63.9 | 38.26 | 2.72 | 84.9 | 64.7 |
| high | full | 16 | 52184 | 48.8 | 0.09 | 53.3 | 88.8 | 69.2 | 7.31 | 1.10 | 100 | 0 | 0.25 | 50.0 | 30.84 | 3.08 | 88.1 | 69.8 |
| high | host_mode | 16 | 52184 | 49.1 | 0.09 | 53.8 | 89.0 | 69.3 | 7.15 | 1.10 | 101 | 0 | 0.29 | 50.0 | 53.74 | 3.14 | 88.5 | 69.9 |

## By map_change

Each level has different worlds (layout, crowd, robot path), so this table mixes the factor with everything else; variants within a row are comparable (same clouds). For the factor itself, run a controlled sweep (run_batch --loc-error sweep).

| map_change | variant | runs | gt | mota | motp | idf1 | recall | precision | idsw_per_min | fp_per_frame | mt | ml | vel_rmse | id_kept_occl | false_moving_per_min | false_tracks_per_min | det_recall | det_precision |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| none | full | 36 | 100582 | 39.7 | 0.09 | 55.2 | 87.5 | 64.8 | 4.79 | 1.14 | 195 | 4 | 0.24 | 59.0 | 28.11 | 3.06 | 86.8 | 64.7 |
| none | host_mode | 36 | 100582 | 39.7 | 0.09 | 54.7 | 87.6 | 64.8 | 4.69 | 1.14 | 195 | 4 | 0.28 | 60.0 | 48.13 | 3.02 | 86.9 | 64.8 |
| some | full | 18 | 39710 | -5.5 | 0.09 | 38.7 | 83.9 | 48.5 | 4.87 | 1.68 | 85 | 2 | 0.22 | 46.8 | 24.13 | 4.47 | 84.0 | 48.2 |
| some | host_mode | 18 | 39710 | -5.0 | 0.09 | 40.0 | 84.0 | 48.7 | 4.64 | 1.67 | 86 | 2 | 0.27 | 50.0 | 40.34 | 4.64 | 84.2 | 48.2 |
| many | full | 11 | 31695 | 42.6 | 0.10 | 57.0 | 84.9 | 66.9 | 5.08 | 1.03 | 64 | 7 | 0.27 | 70.6 | 8.02 | 3.03 | 84.4 | 66.9 |
| many | host_mode | 11 | 31695 | 42.7 | 0.10 | 57.0 | 85.0 | 66.9 | 4.85 | 1.03 | 64 | 7 | 0.31 | 64.7 | 13.23 | 3.36 | 84.7 | 67.0 |

## Recall (%) by role

| role | full | host_mode |
|---|---|---|
| crosser | 87.4 | 87.5 |
| follower | 97.8 | 97.8 |
| group | 52.6 | 53.3 |
| seated | 38.9 | 38.8 |
| stander | 92.6 | 92.6 |
| stop_go | 88.5 | 88.8 |
| walker | 89.1 | 89.1 |

## Recall (%) by range

| range | full | host_mode |
|---|---|---|
| 0-2m | 97.8 | 97.9 |
| 2-4m | 90.8 | 91.0 |
| 4-6m | 77.5 | 77.6 |

## Per world

| run | family | people | robot | density | loc_error | map_change | visible % | rtf | full MOTA | full IDF1 | host_mode MOTA | host_mode IDF1 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| w00_bld_aws_bookstore | bld_aws_bookstore | 5 | static | high | medium | none | 55.3 | 0.993 | -15.8 | 19.1 | -15.7 | 19.2 |
| w01_bld_aws_hospital | bld_aws_hospital | 18 | patrol | medium | medium | none | 15.8 | 0.975 | 89.4 | 82.9 | 90.2 | 76.0 |
| w02_bld_aws_small_house | bld_aws_small_house | 3 | guide | low | medium | none | 76.5 | 0.973 | 0.8 | 39.6 | -2.1 | 35.0 |
| w03_bld_aws_small_warehouse | bld_aws_small_warehouse | 12 | rotate | high | high | none | 29.3 | 0.998 | 45.5 | 49.0 | 47.3 | 49.4 |
| w04_bld_clearpath_office | bld_clearpath_office | 17 | rotate | high | none | none | 34.9 | 0.999 | 96.7 | 78.3 | 96.5 | 78.7 |
| w05_bld_fuel_cafe | bld_fuel_cafe | 9 | patrol | high | low | none | 35.1 | 0.998 | 34.7 | 48.0 | 34.9 | 48.0 |
| w06_bld_iscas_museum | bld_iscas_museum | 6 | guide | low | low | none | 29.5 | 0.998 | 23.4 | 47.2 | 27.3 | 47.4 |
| w07_bld_pal_home | bld_pal_home | 7 | static | medium | none | none | 28.6 | 0.998 | -14.2 | 43.0 | -14.5 | 44.4 |
| w08_bld_pal_office | bld_pal_office | 7 | rotate | low | low | none | 4.2 | 0.999 | 97.1 | 80.2 | 96.5 | 79.9 |
| w09_bld_pal_small_office | bld_pal_small_office | 3 | patrol | low | high | none | 43.2 | 0.998 | -163.6 | 25.7 | -165.4 | 25.6 |
| w10_bld_rmf_airport_terminal | bld_rmf_airport_terminal | 18 | guide | high | medium | none | 8.6 | 0.984 | 67.8 | 57.1 | 67.8 | 57.1 |
| w11_bld_rmf_clinic | bld_rmf_clinic | 18 | rotate | high | high | none | 31.1 | 0.985 | 91.8 | 67.2 | 92.2 | 67.2 |
| w12_bld_rmf_hotel | bld_rmf_hotel | 18 | guide | high | low | none | 19.3 | 0.998 | 83.8 | 82.5 | 83.4 | 81.5 |
| w13_bld_rmf_office | bld_rmf_office | 3 | rotate | low | high | none | 21.3 | 0.998 | -228.8 | 14.6 | -230.4 | 14.3 |
| w14_bld_tb3_house | bld_tb3_house | 5 | static | high | low | none | 17.7 | 0.998 | -97.5 | 15.3 | -98.1 | 15.1 |
| w15_bld_willow_garage | bld_willow_garage | 18 | rotate | medium | medium | none | 12.7 | 0.998 | 90.2 | 77.8 | 90.2 | 77.8 |
| w16_open_office | open_office | 3 | guide | low | medium | none | 56.4 | 0.997 | -8.6 | 25.5 | -7.5 | 25.1 |
| w17_corridor | corridor | 18 | patrol | high | low | none | 8.8 | 0.998 | -6.2 | 47.7 | -6.4 | 47.2 |
| w18_lobby | lobby | 5 | patrol | low | none | some | 31.0 | 0.998 | 1.9 | 38.2 | 1.8 | 40.1 |
| w19_cafeteria | cafeteria | 4 | static | high | none | some | 38.0 | 0.998 | -274.0 | 14.5 | -272.6 | 14.5 |
| w20_warehouse | warehouse | 14 | guide | medium | high | some | 26.5 | 0.998 | 55.2 | 49.3 | 55.7 | 49.2 |
| w21_classroom | classroom | 4 | rotate | high | low | none | 29.5 | 0.998 | 89.8 | 59.1 | 89.5 | 59.2 |
| w22_lab | lab | 3 | rotate | medium | high | none | 61.4 | 0.998 | -3.3 | 24.1 | -3.9 | 20.9 |
| w23_library | library | 3 | guide | low | low | many | 57.6 | 0.998 | 5.4 | 35.8 | 5.7 | 35.9 |
| w24_retail | retail | 5 | static | low | none | some | 17.6 | 0.998 | 91.6 | 69.2 | 93.6 | 69.9 |
| w25_open_office | open_office | 16 | guide | high | low | many | 28.1 | 0.979 | 69.4 | 58.3 | 69.4 | 58.2 |
| w26_corridor | corridor | 14 | static | medium | none | many | 12.6 | 0.998 | 4.8 | 54.7 | 5.0 | 54.1 |
| w27_lobby | lobby | 13 | static | medium | none | some | 31.5 | 0.998 | 70.4 | 68.6 | 71.2 | 70.7 |
| w28_cafeteria | cafeteria | 5 | guide | medium | none | none | 49.9 | 0.995 | -104.4 | 27.3 | -105.1 | 27.3 |
| w29_warehouse | warehouse | 18 | rotate | medium | medium | some | 8.9 | 0.998 | 77.1 | 59.5 | 75.9 | 59.1 |
| w30_classroom | classroom | 3 | static | low | none | some | 36.6 | 0.998 | -85.7 | 3.2 | -85.5 | 3.2 |
| w31_lab | lab | 6 | patrol | medium | high | some | 32.5 | 0.998 | 17.6 | 35.5 | 21.2 | 37.0 |
| w32_library | library | 4 | patrol | low | low | some | 21.6 | 0.998 | -194.8 | 17.6 | -191.3 | 17.8 |
| w33_retail | retail | 5 | patrol | medium | medium | some | 18.6 | 0.998 | -68.3 | 32.2 | -78.8 | 30.1 |
| w34_open_office | open_office | 8 | patrol | medium | medium | none | 17.8 | 0.998 | -98.9 | 25.0 | -95.9 | 25.2 |
| w35_corridor | corridor | 18 | guide | high | high | none | 11.6 | 0.997 | 40.1 | 61.4 | 40.6 | 61.6 |
| w36_lobby | lobby | 11 | static | medium | high | none | 45.9 | 0.998 | 64.5 | 66.9 | 64.9 | 67.0 |
| w37_cafeteria | cafeteria | 3 | patrol | low | none | some | 43.1 | 0.998 | -238.6 | 21.1 | -236.4 | 27.1 |
| w38_warehouse | warehouse | 9 | rotate | low | medium | many | 16.8 | 0.998 | 89.4 | 94.4 | 89.3 | 94.4 |
| w39_classroom | classroom | 2 | static | low | high | none | 45.4 | 0.999 | 63.2 | 38.0 | 62.1 | 38.1 |
| w40_bld_distribution_warehouse | bld_distribution_warehouse | 16 | static | medium | high | none | 29.1 | 0.976 | 99.2 | 79.3 | 99.2 | 79.2 |
| w41_bld_kitchen_dining | bld_kitchen_dining | 3 | patrol | low | none | none | 20.9 | 0.915 | -416.4 | 20.8 | -416.5 | 20.8 |
| w42_floor15 | floor15 | 8 | rotate | low | medium | none | 8.7 | 0.703 | 93.5 | 62.3 | 90.6 | 61.6 |
| w43_depot | depot | 8 | patrol | low | medium | none | 10.4 | 0.959 | 35.3 | 71.8 | 30.0 | 70.5 |
| w44_open_office | open_office | 5 | guide | medium | low | none | 49.4 | 0.99 | 19.6 | 42.8 | 19.9 | 42.9 |
| w45_corridor | corridor | 6 | rotate | low | low | none | 16.5 | 0.998 | 73.3 | 62.6 | 73.9 | 62.6 |
| w46_lobby | lobby | 18 | guide | high | high | some | 28.2 | 0.998 | 52.1 | 48.9 | 52.0 | 48.9 |
| w47_cafeteria | cafeteria | 7 | static | high | none | many | 29.8 | 0.998 | -93.6 | 34.2 | -93.6 | 34.2 |
| w48_warehouse | warehouse | 18 | rotate | high | low | none | 19.1 | 0.998 | 68.2 | 68.9 | 67.6 | 68.5 |
| w49_classroom | classroom | 3 | guide | medium | none | some | 53.9 | 0.998 | -33.4 | 35.0 | -29.2 | 35.5 |
| w50_lab | lab | 3 | static | low | high | none | 63.3 | 0.998 | 97.4 | 68.4 | 97.4 | 68.4 |
| w51_library | library | 6 | guide | medium | medium | many | 33.1 | 0.998 | 24.5 | 55.2 | 24.6 | 54.4 |
| w52_retail | retail | 4 | rotate | low | medium | many | 38.0 | 0.998 | 24.6 | 41.2 | 24.3 | 41.2 |
| w53_open_office | open_office | 9 | rotate | medium | low | some | 32.7 | 0.998 | 58.5 | 46.5 | 59.0 | 46.7 |
| w54_corridor | corridor | 17 | static | high | none | none | 32.9 | 0.998 | 41.5 | 74.3 | 41.6 | 74.4 |
| w55_lobby | lobby | 18 | patrol | high | high | many | 24.4 | 0.998 | 70.5 | 64.6 | 70.3 | 64.7 |
| w56_cafeteria | cafeteria | 3 | static | low | low | some | 27.9 | 0.998 | -420.1 | 10.1 | -420.5 | 10.1 |
| w57_warehouse | warehouse | 15 | static | medium | medium | many | 11.5 | 0.998 | 95.6 | 85.5 | 95.5 | 85.4 |
| w58_classroom | classroom | 3 | static | low | high | some | 32.2 | 0.998 | -36.0 | 25.4 | -35.8 | 45.1 |
| w59_lab | lab | 7 | guide | high | low | none | 54.3 | 0.998 | 70.9 | 70.7 | 70.5 | 69.0 |
| w60_library | library | 8 | patrol | medium | none | none | 30.1 | 0.998 | 67.0 | 48.6 | 67.0 | 48.5 |
| w61_retail | retail | 13 | rotate | high | medium | many | 11.1 | 0.998 | 92.8 | 92.0 | 92.6 | 91.9 |
| w62_lab | lab | 5 | guide | medium | none | some | 39.9 | 0.998 | 79.8 | 49.8 | 79.4 | 51.1 |
| w63_library | library | 15 | patrol | high | none | many | 29.6 | 0.998 | 43.0 | 50.2 | 43.7 | 51.2 |
| w64_retail | retail | 6 | patrol | low | high | some | 16.9 | 0.998 | -26.2 | 40.7 | -26.2 | 40.7 |
