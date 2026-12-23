# Arm control

Goal: teach the four-joint arm to reach the nine board squares. The gripper (motor 15) is not used yet.

**Torque is what holds the arm up. Torque off, or no 12 V, means the arm falls.**

## Before every run

1. Inspect the arm with the 12 V unplugged, especially after a fall.
2. Secure the base. Keep the gripper empty and a soft support under the arm.
3. Keep hands clear and the 12 V plug within reach.
4. Click the VS Code **terminal**. Ctrl+C only works as the emergency stop there.

```powershell
python arm/read_motor_positions.py
python arm/jog_arm.py
```

## Keys

| Key | Meaning |
| --- | --- |
| 1 / 2 / 3 / 4 | Choose base / shoulder / elbow / wrist |
| + / - | Move one small step (20 counts, about 1.76 degrees) |
| b | Undo the last step |
| p | Print readings |
| h | Help |
| q | Normal finish: support the arm, then type RELEASE |
| **Ctrl+C** | **EMERGENCY: torque off immediately. The arm falls.** |

## When something goes wrong

- The program prints a warning and never turns torque off by itself.
- A blocked move, or too much current, goes back one step.
- A small position error is normal: gravity pulls each joint slightly off its goal.
- If the program stops, the arm may still be holding. Run it again to take back control, or support the arm and unplug the 12 V.
- Ctrl+C needs a working USB cable. If it doesn't work, unplug the 12 V.
- A power loss or a motor shutting itself down can still drop the arm.

## Saving the nine squares

```powershell
python arm/teach_squares.py
```

Torque must be off. Hold the arm by hand above a square, and the program saves the joint positions in `arm/square_positions.json`. It only reads from the motors.

| Joint | + | - |
| --- | --- | --- |
| Base | robot's left | robot's right |
| Shoulder, elbow, wrist | down | up |

## Moving to a square

```powershell
python arm/go_to_square.py
```

Hold the arm above square 5, type `GO`, then type a square number. It only hovers. `u` and `d` change the height by 10 mm, from 0 to 40 mm above the taught height. Ctrl+C is still the emergency stop, and the arm falls.

## Test without the arm

```powershell
python arm/tests/simulate_jog.py
python arm/tests/simulate_go_to_square.py
```

These use fake motors. It does not prove the real arm is safe.
