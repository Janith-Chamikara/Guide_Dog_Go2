# Host mission on floor_15

105 trials. Success: the visitor greeted (visitor trials), nobody greeted (no-visitor trials). Interval: 95 % Wilson. Run failures and late starts are not scored.

| Scenario | Trials | Scored | Success | % | 95 % interval | Other results | Time to greet (s, median) | Engagements / trial | On nobody / trial | Names (successes) |
|---|---|---|---|---|---|---|---|---|---|---|
| walk_up | 15 | 15 | 13 | 87 | 62-96 | wrong_person 2 | 7.9 | 1.1 | 0.00 | no name, enrolled 1, no name, not enrolled 8, right name 4 |
| from_side | 15 | 14 | 14 | 100 | 78-100 | late_start 1 | 6.2 | 1.2 | 0.00 | no name, not enrolled 6, right name 7, wrong name 1 |
| far_stop | 15 | 15 | 14 | 93 | 70-99 | wrong_person 1 | 10.1 | 1.1 | 0.00 | no name, not enrolled 3, right name 8, wrong name 3 |
| busy | 15 | 14 | 12 | 86 | 60-96 | late_start 1, wrong_person 2 | 7.1 | 1.4 | 0.00 | no name, not enrolled 5, right name 6, wrong name 1 |
| two_visitors | 15 | 14 | 14 | 100 | 78-100 | late_start 1 | 9.4 | 1.1 | 0.00 | no name, not enrolled 5, right name 7, wrong name 2 |
| pass_by | 15 | 15 | 13 | 87 | 62-96 | false_greet 2 | - | 0.6 | 0.00 | - |
| standing | 15 | 15 | 14 | 93 | 70-99 | false_greet 1 | - | 0.2 | 0.00 | - |
| all visitor trials | 75 | 72 | 67 | 93 | 85-97 | late_start 3, wrong_person 5 | 7.9 | 1.2 | 0.00 | no name, enrolled 1, no name, not enrolled 27, right name 32, wrong name 7 |
| all no-visitor trials | 30 | 30 | 27 | 90 | 74-97 | false_greet 3 | - | 0.4 | 0.00 | - |

## Greetings to someone else

| Trial | Result | Greeted | Engaged by | Then: distance (m) | Speed (m/s) | Moving |
|---|---|---|---|---|---|---|
| h000_walk_up | wrong_person | background | is coming towards me | 10.53 | 1.21 | away |
| h010_busy | wrong_person | background | is coming towards me | 8.93 | 0.87 | away |
| h027_standing | false_greet | stander | stopped further away | 2.44 | 0.0 | still |
| h031_busy | wrong_person | passer | is coming towards me | 1.68 | 1.27 | away |
| h033_pass_by | false_greet | passer | is coming towards me | 2.99 | 1.05 | away |
| h068_pass_by | false_greet | passer | is coming towards me | 10.78 | 0.98 | away |
| h077_walk_up | wrong_person | background | is coming towards me | 7.76 | 0.82 | away |
| h086_far_stop | wrong_person | background | is coming towards me | 7.21 | 1.04 | away |
