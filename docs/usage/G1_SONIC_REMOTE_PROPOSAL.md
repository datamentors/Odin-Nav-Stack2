# Proposal: Unitree remote under SONIC `zmq_manager` (parked)

**Status: not adopted.** The navigation demo runs the robot's own, unpatched SONIC. The change below is written and
parked on the local branch `feat/zmq-manager-remote` of GR00T-WholeBodyControl (not pushed); nothing in the demo
depends on it.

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

- First commit (logic inline in `zmq_manager.hpp`) compiled and linked on the robot (Jetson, `just build`, in a copy
  of the SONIC deploy directory under `~/palermo_dev/sonic`, selected with `SONIC_DIR=... scripts/g1/run_nav_dev.sh`).
- Never run with the remote in hand: Select+A, stick takeover and the hand-back are untested on the robot.
- The existing `run_tests` FK case fails without the reference data on the robot, with or without the change.
- Only `ZMQManager` and the feed code changed; the other input types are untouched.

## Before adopting it

1. Build the refactor and run `unit_tests/test_remote_override.cpp`.
2. On the crane with the remote: Select+A ends the session; sticks walk and turn while armed; release holds the robot
   still; a running goto does not resume while a stick is held and resumes only after 1 s idle.
3. Confirm the existing flows (clips and Kimodo motions in streamed mode, goto with sticks centred) behave as before.
4. Open it as a draft PR on `datamentors/GR00T-WholeBodyControl` and tell the SONIC owners (D11 asked for exactly this).
