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
| Right trigger (hold) | Shooter forward at target ticks/s |
| Right bumper (hold) | Shooter reverse at target ticks/s |
| D-pad up (tap) | Shooter target +50 ticks/s |
| D-pad down (tap) | Shooter target −50 ticks/s |
| Left trigger (hold) | Intake forward (50% power) |
| Left bumper (hold) | Intake reverse (50% power) |
| X (hold) | Hopper to feed position (180° from home); release returns home |
| Y (hold) | Hopper to reverse feed; release returns home |
| Right stick up/down | Drawbridge: up raises (1), down lowers (0); release holds position |

The shooter holds `SHOOTER_TARGET_TPS` (default 1200) on the leader encoder; the follower copies the leader’s applied power each loop. D-pad steps the target by 50. Hopper is manual X/Y only in TeleOp. Auto uses `AUTO_SHOOTER_TARGET_TPS` (1500), waits `AUTO_SPINUP_S` (5 s), then feeds. Hub `SHOOTER` shows set/now ticks/s and power %.

Defaults live in `TeamCode/.../config/TunableValues.java` (`SHOOTER_TARGET_TPS`, `SHOOTER_TPS_STEP`, `SHOOTER_KF`, `SHOOTER_KP`, `AUTO_SHOOTER_TARGET_TPS`, `INTAKE_POWER`, `HOPPER_HOME_POS`, `HOPPER_FEED_POS`).
