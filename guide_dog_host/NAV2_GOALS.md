# How the host states send Nav2 goals, and why

Host mode walks with Nav2 in four states. Two of them only send a goal and wait; two must keep watching a person while they walk. They are built differently on purpose. This note explains the choice (2026-11-12), so it is not undone by accident.

| State | Walks to | While walking it must | Built on |
|---|---|---|---|
| GO_HOME, RETURN (`StationState`) | the station | nothing: send, wait | yasmin's `yasmin_ros::ActionState` |
| APPROACH | 2 m in front of a person | re-send the goal when they move, stop if they walk away | own loop + `NavGoal` |
| GUIDE | the destination | stop if the person falls behind (follow check) | own loop + `NavGoal` |

## The problem: stopping a walk at the moment it arrives

yasmin's `ActionState` sends the goal and then waits until Nav2 answers. While it waits, the state itself cannot do anything else, so a follow check would have to run on another thread and stop the walk from outside with `cancel_state()`. Two facts make that unsafe at the moment of arrival:

1. **yasmin keeps the goal after it finishes.** `ActionState::result_callback` stores the result but never clears `goal_handle`, so `cancel_state()` still tries to cancel it afterwards (`src/yasmin/yasmin_ros/include/yasmin_ros/action_state.hpp`).
2. **Foxy throws when asked to cancel a finished goal.** The action client forgets a goal when its result arrives (`goal_handles_.erase` in `/opt/ros/foxy/include/rclcpp_action/client.hpp`), and `async_cancel_goal` then throws `UnknownGoalHandleError`. `cancel_state()` does not catch it.

Example, with the follow check on a second thread:

| Time | Thread 1 (waiting for Nav2) | Thread 2 (follow check) |
|---|---|---|
| 12:00:00.000 | Nav2: "arrived at the fridge" | |
| 12:00:00.010 | | sees the person 3.6 m away: `cancel_state()` |
| 12:00:00.011 | | cancel of a finished goal: `UnknownGoalHandleError`, uncaught in an executor thread: `host_fsm` stops, in front of the person |

## The options

| Option | How the follow check would work | Verdict |
|---|---|---|
| **A.** `ActionState` + cancel from a callback (how `guide_dog_mission`'s PATROL stops for a person) | A callback on another thread watches the person and calls `cancel_state()` | The race above |
| **B.** `ActionState` + its feedback handler | Check the person each time Nav2 reports progress, cancel from there | Same cancel, same race |
| **C.** yasmin `Concurrence` (states in parallel: walk + watch) | The "watch" state ends when the person falls behind | Our yasmin waits for **every** state to finish (`concurrence.cpp` joins all threads), so "watch" must still cancel "walk" itself: same race, plus two threads |
| **D.** Patch yasmin's `ActionState` | Clear `goal_handle` in the result callback, catch `UnknownGoalHandleError` in `cancel_state()` | Would make A and B safe, but changes vendored code that every Nav2 state uses; needs its own tests, like the `nav2_behavior_tree` patch |
| **E.** Own loop + `NavGoal` (chosen) | One thread does "arrived?" first, then "following?", then cancels | No race; about 90 lines of our own code |

## What was chosen: E

`NavGoal` (`include/guide_dog_host/nav_goal.hpp`, `src/nav_goal.cpp`) sends one `NavigateToPose` goal at a time, keeps results **by goal ID** (a late result for an earlier goal never counts for the current one), and cancels with the "already finished" error caught. GUIDE's loop, every 50 ms on the state's own thread:

```cpp
rclcpp_action::ResultCode code;
if (nav_.finished(code)) {          // 1. arrived (or failed)? Then that is the outcome
  if (code == rclcpp_action::ResultCode::SUCCEEDED) {
    return "ARRIVED";
  }
  ...
}
// 2. only while still walking: is the person following?
...
if (/* over follow_range for follow_lag_time, or unseen for follow_lost_time */) {
  nav_.cancel();                    // catches UnknownGoalHandleError
  return "LAGGING";
}
```

Because both checks run one after the other on one thread, and the arrival is always looked at first, the race cannot happen.

This is not a new pattern. APPROACH has worked this way since 2026-11-03, because it re-sends its goal as the person moves, and that worked on the robot (2026-11-05: 4 visits). On 2026-11-12 its goal code was moved, line for line, into `NavGoal`, so APPROACH and GUIDE share one implementation (`nav_.send()`, `nav_.finished()`, `nav_.cancel()` instead of the old `send_goal()`, `goal_finished()`, `cancel_goal()`). APPROACH has no offline test, so the move is checked on the next robot run.

**What it costs:** our own small Nav2 helper to maintain, and GUIDE/APPROACH look different from GO_HOME/RETURN in the code. The yasmin viewer shows all of them the same way.

**When to reconsider:** if the code should look uniform, option D (a small, testable yasmin patch) would let GUIDE and APPROACH go back to yasmin's `ActionState`. It would not change what the robot does.

## Found on the way: patrol mode has this race

`guide_dog_mission`'s PATROL stops for a person exactly like option A: `PatrolState::face_callback` calls `cancel_state()` with no `try`/`catch` (`src/guide_dog_mission/src/states/patrol_state.cpp`). If the camera confirms a person at the moment the robot reaches a waypoint, `main_fsm` could stop the same way. Not seen on the robot so far; not fixed (2026-11-12).
