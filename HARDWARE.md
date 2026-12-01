# Hardware map

Source of truth: `IronEaglesConfig.xml`, `IronEaglesHardware.java`, `TunableValues.java`, and Robot Controller logs.

Motor SKUs for drive / intake / shooter are `UnspecifiedMotor` in the config, so they are not listed as a specific REV part.

## Hubs

| Device | Where | Notes |
|---|---|---|
| REV Control Hub v1.0 | Robot (embedded USB portal) | Module **173**, serial `bf9039506746b36b` |
| REV Expansion Hub 2 | RS-485 from Control Hub | Module **2**. Logs have shown it power-cycle |

Config names are the hub port (`chPort0` = Control Hub motor port 0, `ehServo0` = Expansion Hub servo port 0, and so on). What is plugged in lives in the comments in `IronEaglesConfig.xml` and in the tables below. Java fields in `IronEaglesHardware.java` keep the use as their name (`intake`, `shooter`, ...).

## Control Hub motors (ports 0–3)

| Config name | Motor jack | Encoder jack |
|---|---|---|
| `chPort0` | Front right drive (mecanum). Software reverses this motor. | — |
| `chPort1` | Back right drive (mecanum) | — |
| `chPort2` | Back left drive (mecanum) | — |
| `chPort3` | Front left drive (mecanum) | — |

## Expansion Hub motors (ports 0–3)

| Config name | Motor jack | Encoder jack |
|---|---|---|
| `ehPort0` | Intake. Open-loop power (`INTAKE_POWER`, default 50%). | **RIGHT** odometry pod |
| `ehPort1` | No motor | **LEFT** odometry pod |
| `ehPort2` | Shooter (leader). Software velocity loop holds `SHOOTER_TARGET_TPS` (default 1200, d-pad ±50). | Shooter motor's own encoder |
| `ehPort3` | Shooter follower. Every loop it gets `ehPort2`'s applied power × `SHOOTER_FOLLOW_DIR`. | **REAR** odometry pod (the X wheel, side-to-side) |

Motor directions (`*_DIR`, +1 or −1) live in `TunableValues.java`.

Heading and field X/Y come from **mecanum drive-motor encoders + Control Hub IMU** (`MecanumImuOdometry`). Dead-wheel pods are still plugged in on EH ports but are **not** used for pose. Hub mount: logo RIGHT, USB DOWN (`IMU_LOGO_DIRECTION` / `IMU_USB_DIRECTION`). Scale: `DRIVE_TICKS_PER_INCH`, `DRIVE_STRAFE_TICKS_PER_INCH`.

## Servos and other devices

| Config name | Plug | Hardware |
|---|---|---|
| `chServo0` | Control Hub servo / PWM port 0 | REV Blinkin LED Driver. The LED strip plugs into the Blinkin, not a hub port. |
| `chServo4` | Control Hub servo / PWM port 4 | Drawbridge servo. Position **1 = up**, **0 = down**. |
| `ehServo0` | Expansion Hub servo / PWM port 0 | Hopper: REV Smart Servo in **angular (position) mode** (program with the REV SRS Programmer if it was left in continuous). Home = 0.5; feed = 1.0 / reverse = 0.0. |
| `imu` | Control Hub embedded | BHI260AP (`ControlHubImuBHI260AP`). Do not rename. |
| `camera` | Control Hub USB | Webcam serial **`D8EE2F6F`** (Logitech C920). Logs have shown USB permission declined / not streaming. |

## Not in the robot config

These exist on the robot or at the field, but there is no hub port to list:

- Driver Hub and two gamepads (USB to the Driver Hub)
- Blinkin LED strip (12 V from the Blinkin)
- Exact drive / intake / shooter motor part numbers
- Which Control Hub USB jack the webcam uses
- OctoQuad (removed)

## Runtime check

Hardware-map dump should show **8 motors (`chPort0`–`chPort3`, `ehPort0`–`ehPort3`), 2 servos (`ehServo0`, `chServo4`), 1 IMU (`imu`), 1 webcam, 1 Blinkin (`chServo0`)**.
