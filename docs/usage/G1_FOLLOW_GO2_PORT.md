# G1: Go2 follow and latency improvements (ported, branch `feat/g1-faster-nav`)

Source: two Go2 branches that are not on `main` yet: `origin/fix/go2-follow-oscillation` (`bff1697`) and
`origin/fix/go2-follow-face-while-walking` (`b34faa1`, stacked on the first). The NeuPAN part of the port
(`NeuPAN/neupan/ros/neupan_ros.py`, `NeuPAN/neupan/util/follow_speed.py`) is the Go2 diff applied unchanged, so it merges
without conflict when those branches land (identical hunks). Everything else is G1 code.

Status: **implemented, unit-tested and merged into `feat/g1-odin-nav`; reported tested on the robot walking by itself (no crane), the measurements are not recorded yet** (`G1_ODIN_INTEGRATION_PLAN.md` 12.10 has the run and the open problems). Judge: the heading weave on a 2 m goal
(predictor), and follow at walking pace with the person stepping aside (reference speed, reach, mask).

## What was ported

| Go2 change | G1 |
|---|---|
| NeuPAN Smith predictor on (`bff1697`) | `robots/g1/neupan/config.yaml smith_predictor`: enabled, `fixed_lag_sec 0.20` (Go2 0.10: the G1 chain is /cmd_vel, bridge 20 Hz, ZMQ, motion server, SONIC planner frames at 10 Hz, gait), `max_tau_sec 0.35`, velocity from the Odin odometry twist (falls back to the last command when it is stale). The 0.20 s is an estimate: tune from the weave in the NeuPAN log. |
| Follow reference speed (`b34faa1`) | `g1_follow.follow_speed()` (same function as the Go2's) with G1 numbers: 0.50 m/s near the person (the default walking speed, equal to NeuPAN `ref_speed`), no rise with the distance (the G1 is capped at 0.50 m/s since 2026-12-15, NeuPAN `max_speed` and the bridge `speed_cap`; the function still ramps if `far` is raised), falling to 0.20 with the person 10 to 50 degrees to a side. Published on `/neupan/follow_ref_speed` before every goal and on every tick while walking (NeuPAN forgets it after 1.5 s). NeuPAN side: `follow_speed` block, enabled; clamped to `planner.yaml max_speed` (0.60). |
| Reacquire reach grows with the time unseen (`b34faa1`) | `g1_follow.reacquire_reach()`: 1.2 m, plus 0.8 m per second unseen after 0.5 s, at most 2.5 m. For a person who left the 90 degree view and came back under a new track id. |
| Mask the followed person from NeuPAN (`4e0de79`, already in the Go2 base) | `g1_follow` publishes `nav_interfaces/FollowTarget` on `/waypoint_manager/follow_target` (map frame, radius 0.40 m) while the person is in sight and `valid=false` when they are not or the follow ends. NeuPAN `follow_target` block enabled. Only `g1_follow` publishes it, so goto is unaffected. The sliding map has its own mask switch (`follow_target_enable`), left off: it works in the `odom` frame, and NeuPAN's own mask is enough. |

## Not ported (not applicable)
- The turn lead for `/atomic_move/turn`: the G1 turns in place with an IDLE frame and a moving facing target.
- 5 Hz follow loop, replan cooldown: the G1 has 4 Hz and 0.25 s already.
- Takeover check (the Unitree remote does not work under SONIC here) and `RateMeter` (only logging).
- The mission manager's follow search (`enable_follow_search`) turns with `/atomic_move/turn`, a service the G1 stack
  does not use. "Turn toward where the person left" for the G1 would be done in `g1_follow` (still open).

## Tests
- `dm-voice_robot_demo/g1-motion-scripts/test_g1_follow.py`: speed profile, reach growth, speed before goal and while the
  goal stands, no speed while waiting, mask valid / invalid / at the end, replacement track after a longer absence.
- `NeuPAN/example/sw01_bench/test_follow_speed.py`: `effective_ref_speed` (stale, clamp, curvature governor).
- Not covered by a test: the predictor itself (needs NeuPAN with torch; checked on the robot's startup log).
