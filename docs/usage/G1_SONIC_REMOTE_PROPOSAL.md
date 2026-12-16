# Proposal: Unitree remote under SONIC `zmq_manager` (parked)

**Status (2026-12-14): built and unit-tested on the robot, not yet run with the remote in hand.** The patch lives on the local
branch `feat/zmq-manager-remote` of GR00T-WholeBodyControl (3 commits, not pushed). The robot's demo supervisor can run it
(`--deploy-dir ~/palermo_dev/sonic/gear_sonic_deploy`, the patched copy; the robot's own SONIC is untouched). Without the
remote, or with the sticks centred, nothing changes, and the other input types are not touched.

## Problem

Navigation needs SONIC started with `--input-type zmq_manager` (planner frames from the nav bridge, streamed motions
for clips). `zmq_manager` never reads the Unitree wireless remote (only `gamepad_manager`, `Gamepad` and
`InterfaceManager` do), so with navigation armed the operator has no remote e-stop and no way to take over by hand
(the Go2 has both). Today the only stops are the page's STOP, the `o` key in the controller, `EMERGENCY_STOP.sh` and
the hardware e-stop (`docs/usage/G1_ODIN_INTEGRATION_PLAN.md`, D11).

## Proposal

`zmq_manager` also reads the remote (`LowState.wireless_remote`, already read each tick for the other input types):

| Input | Effect |
|---|---|
| Select + A together | emergency stop (same as the `o` key; ends the SONIC session) |
| Left stick | PLANNER mode only: walk, `SLOW_WALK` 0.4 m/s, 45-degree bins, stick up = along the facing direction |
| Right stick | turns the facing direction (0.02 rad per tick at full deflection) |
| Start, D-pad, face buttons | not mapped |

While a stick is outside the 0.15 dead zone the planner topic is ignored. After release the robot stays idle until
1 s has passed **and** the planner stream sends an `IDLE` frame, so a goto that is still running does not walk the
robot off when the stick is let go (the operator cancels it on the page, or it ends). With the remote off or the
sticks centred nothing changes: every override call returns false.

## Change (about 100 lines, GR00T-WholeBodyControl `gear_sonic_deploy/src/g1/g1_deploy_onnx_ref`)

- `include/input_interface/zmq_manager.hpp`: `UpdateGamepadRemoteData`, the e-stop and override hooks in `update()` and
  the planner branch of `handlePlannerInput`.
- `src/g1_deploy_onnx_ref.cpp`: a `dynamic_cast<ZMQManager*>` branch next to the `GamepadManager` one that feeds the
  remote packet.
- Branch `feat/zmq-manager-remote`, second commit (work in progress): the logic moved to
  `include/input_interface/remote_override.hpp` (pure, injectable clock) with gtest cases in
  `unit_tests/test_remote_override.cpp`. Written, **not built or run yet**.

## What was checked, and what was not

- 2026-12-14, on the robot (Jetson, `just build` in `~/palermo_dev/sonic`): the refactor builds and `run_tests
  --gtest_filter='RemoteOverride*'` passes 12/12. The first run failed one case: the deploy builds with `-O3 -ffast-math`, under
  which `std::isfinite` may be folded to true, so a NaN/Inf stick would have counted as deflected. Fixed with a bit-level check
  (third commit) and the sticks are clamped to [-1, 1].

- First commit (logic inline in `zmq_manager.hpp`) compiled and linked on the robot (Jetson, `just build`, in a copy
  of the SONIC deploy directory under `~/palermo_dev/sonic`, selected with `SONIC_DIR=... scripts/g1/run_nav_dev.sh`).
- Never run with the remote in hand: Select+A, stick takeover and the hand-back are untested on the robot (test plan below).
- The existing `run_tests` FK case fails without the reference data on the robot, with or without the change.
- Only `ZMQManager` and the feed code changed; the other input types are untouched.

## Before adopting it

1. ~~Build the refactor and run `unit_tests/test_remote_override.cpp`~~ (done on the robot, 12/12).
2. On the crane with the remote: Select+A ends the session; sticks walk and turn while armed; release holds the robot
   still; a running goto does not resume while a stick is held and resumes only after 1 s idle.
3. Confirm the existing flows (clips and Kimodo motions in streamed mode, goto with sticks centred) behave as before.
4. Open it as a draft PR on `datamentors/GR00T-WholeBodyControl` and tell the SONIC owners (D11 asked for exactly this).

## Test plan with the remote in hand (robot supported or on the crane)

Start the controller for **Navigation + motions** from the app (the supervisor then runs the patched SONIC), take control, arm.
1. Remote on, sticks centred: arm, goto 1 m, it walks as before (no takeover); disarm.
2. During a goto, push the left stick: the planner frames are ignored and the robot walks where the stick points (SLOW_WALK);
   push the right stick: it turns. Release: it stands still for at least 1 s, and does not resume the goto while the planner
   stream is still walking (Cancel on the page ends it).
3. Select + A together: the controller reports `EMERGENCY STOP (remote Select+A)` and the session ends (the supervisor sees
   `controller exited` and disarms navigation).
4. Remote off (or out of range): nothing changes; a clip in streamed mode still plays; Kimodo motions unaffected.
Stop at any step with the page STOP, the `o` key, `~/palermo_dev/EMERGENCY_STOP.sh` or the hardware e-stop.
