# Gamepad controls

TeleOp: `IronEaglesTeleOp2026`.

## Gamepad 1 (driver)

| Input | Action |
|---|---|
| Left stick | Drive, robot-centric (stick-up = robot forward, stick-right = strafe right) |
| Right stick left/right | Turn |
| Back | Reset heading to the TeleOp start heading. After Autonomous that is the park heading (intake facing your alliance wall); otherwise the alliance start heading (intake facing the start wall). Point the robot that way first. |

During **INIT** (before pressing start):

| Input | Action |
|---|---|
| B | Alliance RED |
| X | Alliance BLUE |
| Y | Ignore Autonomous' final pose; start from the alliance start pose |

## Gamepad 2 (operator)

| Input | Action |
|---|---|
| Right trigger (hold) | Shooter forward at power |
| Right bumper (hold) | Shooter reverse at power |
| D-pad up (tap) | Shooter power +5% |
| D-pad down (tap) | Shooter power −5% |
| Left trigger (hold) | Intake forward (50% power) |
| Left bumper (hold) | Intake reverse (50% power) |
| X (hold) | Hopper to feed position (180° from home); release returns home |
| Y (hold) | Hopper to reverse feed; release returns home |
| Right stick up/down | Drawbridge: up raises (1), down lowers (0); release holds position |

The shooter starts at 50% open-loop power (D-pad ±5%, 0–100%). Hub `SHOOTER` shows commanded %, applied %, and measured ticks/s. Logs print `[FLYWHEEL] power= now=` about every 0.2 s while spinning.

Defaults live in `TeamCode/.../config/TunableValues.java` (`SHOOTER_POWER`, `SHOOTER_POWER_STEP`, `INTAKE_POWER`, `HOPPER_HOME_POS`, `HOPPER_FEED_POS`).
