# SOFTWARE-ONLY TEST for go_to_square.py, using fake motors.
# Run from the project folder:  python arm/tests/simulate_go_to_square.py

import builtins
import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
sys.modules["msvcrt"] = types.ModuleType("msvcrt")
time.sleep = lambda seconds: None
import dynamixel_sdk

SAVED = {
    "1": [5716, 1772, 2340, 2977], "2": [2022, 1620, 2444, 3017], "3": [6441, 1773, 2344, 3007],
    "4": [5851, 2061, 2085, 2973], "5": [1974, 1999, 2162, 2951], "6": [6323, 1962, 2185, 2896],
    "7": [5910, 2241, 1860, 2936], "8": [1984, 2249, 1813, 3043], "9": [6257, 2330, 1706, 3071],
}
motors = {}
torque_off_writes = []
base_seen = []
fault = {}


class FakePort:
    is_using = False
    def __init__(self, name): pass
    def openPort(self): return True
    def setBaudRate(self, rate): return True
    def closePort(self): pass
    def clearPort(self): pass


class FakeProtocol:
    def __init__(self, version): pass
    def read(self, port, motor_id, address):
        motor = motors[motor_id]
        if address == 132 and motor[64] == 1:
            goal = motor[116] + fault.get("sag", {}).get(motor_id, 0)
            if fault.get("blocked") == motor_id:
                goal = motor[132]
            step = max(-9, min(9, goal - motor[132]))
            motor[132] = motor[132] + step
            if motor_id == 11:
                base_seen.append(motor[132])
        return motor.get(address, 0) % 2 ** 32, 0, 0
    def write(self, port, motor_id, address, value):
        if address == 64 and value == 0:
            torque_off_writes.append(motor_id)
        if address == 116 and motors[11][64] == 1 and fault.get("ctrl_c"):
            fault["ctrl_c"] = fault["ctrl_c"] - 1
            if fault["ctrl_c"] == 0:
                raise KeyboardInterrupt
        motors[motor_id][address] = value
        return 0, 0
    read1ByteTxRx = read2ByteTxRx = read4ByteTxRx = read
    write1ByteTxRx = write2ByteTxRx = write4ByteTxRx = write


dynamixel_sdk.PortHandler = FakePort
dynamixel_sdk.PacketHandler = FakeProtocol
import go_to_square as program

program.load_squares = lambda: {
    name: {11: n[0], 12: n[1], 13: n[2], 14: n[3]} for name, n in SAVED.items()}
program.START_HEIGHT_MM = 0        # these tests compare with the taught positions
failures = []


def run(name, start, answers, should_release, faults=None):
    fault.clear()
    fault.update(faults or {})
    torque_off_writes.clear()
    base_seen.clear()
    for number, motor_id in enumerate([11, 12, 13, 14]):
        motors[motor_id] = {64: 0, 70: 0, 84: 800, 116: start[number], 132: start[number],
                            126: 0, 146: 30, 48: 4095, 52: 0}
    motors[15] = {64: 1, 70: 0, 116: 2659, 132: 2659, 126: 0, 146: 30}
    # The gripper starts ON here, to prove the emergency stop turns it off too.
    remaining = iter(answers)

    def fake_input(text=""):
        answer = next(remaining)
        if answer == "CTRL_C":
            raise KeyboardInterrupt
        if answer == "EOF":
            raise EOFError
        return answer

    builtins.input = fake_input
    try:
        program.go_to_square()
    except StopIteration:
        pass
    ok = torque_off_writes == ([11, 12, 13, 14, 15] if should_release else [])
    if base_seen and max(base_seen) - min(base_seen) > 1200:
        ok = False                     # the base must never spin a full turn
    return name, ok


def check(result, extra=True):
    ok = result[1] and extra
    print("RESULT", "PASS" if ok else "FAIL", "-", result[0])
    if not ok:
        failures.append(result[0])


def close_to(name):
    for number, motor_id in enumerate([11, 12, 13, 14]):
        difference = motors[motor_id][132] - SAVED[name][number]
        if motor_id == 11:
            difference = (difference + 2048) % 4096 - 2048
        if abs(difference) > 9:
            return False
    return True


NEAR_5 = [1990, 2010, 2150, 2940]
NEAR_5_EXTRA_TURN = [1990 + 4096, 2010, 2150, 2940]
ALL = list("123654789") + list("192837465")
for square in "123456789":
    check(run("5 to " + square, NEAR_5, ["GO", square, "q", ""], False), close_to(square))
    check(run("5 to " + square + ", base one turn ahead", NEAR_5_EXTRA_TURN,
              ["GO", square, "q", ""], False), close_to(square))
check(run("tour of all squares, then release", NEAR_5, ["GO"] + ALL + ["q", "RELEASE"], True), close_to("5"))
SAG = {12: 15, 13: 13, 14: 12}
check(run("gravity sag is corrected", NEAR_5, ["GO", "9"], False, {"sag": SAG}),
      all(abs(motors[m][132] - SAVED["9"][i]) <= 3 for i, m in enumerate([11, 12, 13, 14]) if m != 11))
check(run("sag tour of all squares", NEAR_5, ["GO"] + ALL, False, {"sag": SAG}), close_to("5"))
run("too much sag", NEAR_5, ["GO", "8"], False, {"sag": {12: 100}})
check(("correction never goes past its limit", True), abs(motors[12][116] - SAVED["8"][1]) <= 60)
check(run("too far from any square", [1990, 1000, 2150, 2940], ["GO"], False), motors[11][64] == 0)
check(run("shoulder blocked", NEAR_5, ["GO", "2"], False, {"blocked": 12}),
      all(abs(motors[m][116] - motors[m][132]) <= 9 for m in [11, 12, 13, 14]))
check(run("Ctrl+C while moving", NEAR_5, ["GO", "9"], True, {"ctrl_c": 40}))
check(run("Ctrl+C while waiting for a square", NEAR_5, ["GO", "2", "CTRL_C"], True),
      all(motors[m][64] == 0 for m in motors))
check(run("Ctrl+C at the prompt, as EOFError", NEAR_5, ["GO", "EOF"], True),
      all(motors[m][64] == 0 for m in motors))
check(run("Ctrl+C at the RELEASE question", NEAR_5, ["GO", "q", "CTRL_C"], True),
      all(motors[m][64] == 0 for m in motors))
check(run("bad input", NEAR_5, ["GO", "0", "x", "", "q", "RELEASE"], True))

# ---------- Height ----------
from arm_math import raise_position
import math


def gripper(p):
    # Forward: joint numbers -> (distance out, height, tilt) in mm and counts.
    k = 2 * math.pi / 4096
    lean = (p[12] - 2048) * k + math.atan2(24, 128)
    drop = (p[12] + p[13] - 4064) * k
    return (130.23 * math.sin(lean) + 124 * math.cos(drop),
            130.23 * math.cos(lean) - 124 * math.sin(drop), p[12] + p[13] + p[14])


all_good = True
raised = {}
for height in [0, 10, 20, 30, 40]:
    for name, p in program.load_squares().items():
        before = gripper(p)
        lifted = raise_position(p, height)
        after = gripper(lifted)
        raised[(name, height)] = lifted
        if (abs(after[0] - before[0]) > 0.5 or abs(after[1] - before[1] - height) > 0.5
                or after[2] != before[2] or lifted[11] != p[11]):
            all_good = False
check(("lifting goes straight up and keeps the tilt", all_good))

no_dips = True
for height in [0, 20, 40]:
    for a in SAVED:
        for b in SAVED:
            first, last = raised[(a, height)], raised[(b, height)]
            ends = min(gripper(first)[1], gripper(last)[1])
            for part in range(21):
                middle = {m: first[m] + (last[m] - first[m]) * part / 20 for m in first}
                if gripper(middle)[1] < ends - 5:
                    no_dips = False
check(("no dips between squares", no_dips))

program.START_HEIGHT_MM = 20
check(run("up, down and limits", NEAR_5, ["GO", "u", "9", "u", "u", "u", "d", "1", "q", "RELEASE"], True),
      all(abs(motors[m][132] - raised[("1", 30)][m]) <= 3 for m in [12, 13, 14]))
check(run("raised tour with sag", NEAR_5, ["GO"] + ALL, False, {"sag": SAG}),
      all(abs(motors[m][132] - raised[("5", 20)][m]) <= 3 for m in [12, 13, 14]))

print()
if failures:
    print("FAILED:", failures)
    sys.exit(1)
print("ALL PASS")
