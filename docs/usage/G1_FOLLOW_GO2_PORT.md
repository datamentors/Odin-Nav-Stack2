# G1: Go2 follow and latency improvements to adapt once they are on main

Status: **not implemented on the G1 on purpose.** They live in two Go2 branches that are not merged yet
(`origin/fix/go2-follow-oscillation`, commit `bff1697`; `origin/fix/go2-follow-face-while-walking`, commit `b34faa1`,
stacked on the first). Porting them now would conflict in `NeuPAN/neupan/ros/neupan_ros.py` when those branches merge.
When they are on `main`, adapt the pieces below as one separate commit on top of the G1 work.

What the G1 already has (see `G1_ODIN_INTEGRATION_PLAN.md` 12.8): yaw cap 0.35 rad/s, bridge 20 Hz, tracker 5 Hz,
mission manager dynamic mode with a 0.25 s replan cooldown, follow by track id (`dm-voice_robot_demo`
`g1-motion-scripts/g1_follow.py`, 4 Hz).

## 1. NeuPAN latency compensation (Smith predictor) - config only
- Go2 (`bff1697`): `robots/go2_agx/neupan/config.yaml` `smith_predictor.enable: true`, `fixed_lag_sec: 0.10`,
  `use_solve_time: true`, `max_tau_sec: 0.25`. Reason: goto and follow weaved, the turn rate swinging between its
  limits every 3-4 s, because the plan was based on where the robot was a command ago.
- G1: `robots/g1/neupan/config.yaml` has the same block, disabled. Expected change: enable it with a larger lag
  (about 0.2 s: SONIC applies planner frames at 10 Hz and turns slowly) and `max_tau_sec` to match.
- Check first: whether it needs `odom_feedback` (off for the G1) or only the `velocity_source: odom` it names.
  Judge it on the first 2 m goal: does the heading weave go away without relying only on the lower yaw cap?

## 2. Follow reference speed
- Go2 (`b34faa1`): the follow loop publishes a speed with each goal on `/neupan/follow_ref_speed` (std_msgs/Float32);
  NeuPAN uses it for 1.5 s (`follow_speed:` block in the NeuPAN config, `util/follow_speed.py`,
  `follow_speed_callback` in `neupan_ros.py`). Slower with the person more than ~10 deg to a side (tighter arc toward
  them), faster when far. The pure function is `follow_speed()` in `go2_agx_ros2/logic/follow.py`.
- G1: port `follow_speed()` into `g1_follow.py` and publish with each goal; enable the `follow_speed` block in the G1
  NeuPAN config. The G1 cap is 0.40 m/s (`robots/g1/neupan/planner.yaml max_speed`), so it will only ever slow the
  robot down, which is what keeps the person in view while the G1 turns slowly.

## 3. Better follow tracking
- `reacquire_reach(locked, unseen_s, jump_m, assoc_m, speed_mps, max_m)` (same file): the distance from the last
  position within which a detection is still "the person" grows with the time unseen (they kept walking). G1
  `g1_follow.py` uses a fixed 1.2 m (`REACQUIRE_M`).
- Masking the followed person from NeuPAN's obstacle points: the Go2 bridge publishes the target on
  `/waypoint_manager/follow_target`; the G1 NeuPAN config has the `follow_target` block, disabled. Port: publish it
  from `g1_follow.py` and enable the block, so the planner does not stall in front of the person.

## Not applicable to the G1
- The turn lead for `/atomic_move/turn` (the G1 has no such service; it turns in place with an IDLE frame and a moving
  facing target).
- The 5 Hz follow loop and the replan cooldown (the G1 has 4 Hz and 0.25 s).

## Tests to add with the port
`g1_follow.py`: speed profile and reach growth as pure-function tests (the Go2's `test/test_follow.py` has the
expected numbers); NeuPAN: the config blocks load. Robot: follow at walking pace, person stepping to the side and
out of view for 1-2 s, then back.
