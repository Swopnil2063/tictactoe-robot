# Arm control

The current task is to teach the four-joint arm to reach the nine physical board squares. The gripper remains torque OFF in this first manual controller.

## Normal workflow

With both power sources off, inspect the lab arm, secure the base and arrange a stable, independent catch that allows small commanded motion. Keep hands outside the motion path, the power cutoff accessible and the gripper empty. The arm must be supported at startup, and a fall on loss of torque must be mechanically prevented.

Connect the OpenCR, then USB and 12 V. In the repository with the Python virtual environment activated:

```powershell
python arm/read_motor_positions.py
python arm/jog_arm.py
```

Check all torque values are zero before starting. Type `JOG` when ready.

| Key | Meaning |
| --- | --- |
| + / - | Jog selected joint by 20 counts (about 1.76 degrees) |
| 1 / 2 / 3 / 4 | Select motor 11 / 12 / 13 / 14 |
| C | Confirm clearance and allow commands/resume after a routine pause |
| B | Undo a completed or partial jog |
| P | Print positions and currents |
| Q | Request shutdown (torque remains on) |
| D | Confirm supported shutdown, only after Q |
| Ctrl+C | Pause or lock movement; does not automatically disable torque |

Initially only motor 13 can jog until clearance is confirmed. Tap a key once; do not hold it. To finish, undo along the cleared path if appropriate. Confirm the arm is mechanically supported before Q then D.

## What changed after the fall

- A normal movement timeout now reports the requested and measured positions. If feedback remains healthy and within the monitored motion envelope, the selected motor is commanded to hold its measured position. Other joints retain their existing goals, and motion is paused.
- A serious fault locks out new jog commands. The controller prints feedback if available, but does not automatically release all joints or re-enable a failed motor. The last goal may still be active. Use the power cutoff if motion or force is unsafe, with the catch in place.
- Torque is disabled only through explicitly confirmed supported shutdown. Loss of power, firmware protection, communication loss or another failure can still cause a fall. This is a supervised lab experiment, not a safety-rated system.
- The earlier powered test scripts were retired to avoid accidentally running a controller that automatically releases the arm. Their code is preserved in Git history.

## Code to read

- `jog_arm.py`: keyboard, movement commands, monitoring, pause and shutdown.
- `motor_io.py`: register functions, initialization, temporary limits, setting restoration.
- `detect_motors.py`, `read_motor_positions.py`, `inspect_motor.py`, `test_motor_led.py`: diagnostic tools.

The temporary PWM ceiling remains 88 on motor 11 and 354 on motors 12-14. The profile velocity remains 5 and acceleration remains 1. The current threshold is a software monitor, not a hard current limit. The initial jog window is 340 counts in either direction from the starting pose, not a calibrated mechanical limit.

## Software-only regression test

```powershell
python arm/tests/simulate_jog.py
```

This script installs fake serial/SDK modules only inside its own process. It does not open a physical port. It checks the normal path, movement timeout in both directions, faults, startup mismatch, interrupted operation, confirmation and restoration. Physical validation is still required.
