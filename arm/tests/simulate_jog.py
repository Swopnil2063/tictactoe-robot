"""Software-only regression tests. No real serial port is opened."""
import builtins
import contextlib
import io
import sys
import types
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

serial = types.ModuleType("serial")
class SerialException(Exception):
    pass
serial.SerialException = SerialException
sys.modules["serial"] = serial

sdk = types.ModuleType("dynamixel_sdk")
sdk.COMM_SUCCESS = 0
class Port:
    def __init__(self, name):
        pass
    def openPort(self):
        return True
    def setBaudRate(self, baud):
        return True
    def closePort(self):
        pass

class Packet:
    def __init__(self, version):
        pass
    def read(self, port, mid, address):
        return (registers[mid][address], 0, 0)
    read1ByteTxRx = read2ByteTxRx = read4ByteTxRx = read
    def write(self, port, mid, address, value):
        writes.append((mid, address, value))
        # Critical regression: a torque-OFF write may ONLY follow the
        # operator's explicit D confirmation in every active-session test.
        if address == 64 and value == 0:
            assert confirmed, "Unexpected automatic torque-off!"
        registers[mid][address] = value
        if scenario == "small_start_mismatch" and mid == 11 and address == 116 and registers[mid][64] == 0:
            registers[mid][116] = value - 1
        if scenario == "large_start_mismatch" and mid == 11 and address == 116 and registers[mid][64] == 0:
            registers[mid][116] = value - 30
        if address == 116 and registers[mid][64] == 1:
            if scenario == "timeout" and mid == 13 and value == initial[2] + 20:
                pass
            elif scenario == "return_timeout" and mid == 13 and value == initial[2]:
                registers[mid][132] = value + 19
            else:
                registers[mid][132] = value
            if scenario == "current_fault":
                registers[mid][126] = 351
        if scenario == "lost_enable" and address == 64 and value == 1 and mid == 13:
            return (-1, 0)
        return (0, 0)
    write1ByteTxRx = write2ByteTxRx = write4ByteTxRx = write
    def getTxRxResult(self, result):
        return "mock communication error"
    def getRxPacketError(self, error):
        return "mock motor error"

sdk.PortHandler = Port
sdk.PacketHandler = Packet
sys.modules["dynamixel_sdk"] = sdk
keyboard = types.ModuleType("msvcrt")
sys.modules["msvcrt"] = keyboard

import jog_arm as jog
import motor_io

initial = [2029, 2303, 1848, 3011, 2671]


def run_case(name, keys, expected):
    global registers, writes, scenario, clock, confirmed
    scenario = name
    clock = 0
    confirmed = False
    writes = []
    registers = {}
    for i, mid in enumerate(motor_io.MOTOR_IDS):
        registers[mid] = {
            0: 1020, 10: 0, 11: motor_io.EXPECTED_MODES[i], 12: 255,
            20: motor_io.EXPECTED_OFFSETS[i] % 2**32, 64: 0, 68: 2, 70: 0,
            98: 0, 100: 885, 108: 0, 112: 0, 116: initial[i],
            126: 0, 132: initial[i], 48: 4095, 52: 0
        }
    if name == "wrong_mode":
        registers[12][11] = 4
    if name == "already_enabled":
        registers[12][64] = 1

    def monotonic():
        return clock
    def sleep(sec):
        global clock
        clock += sec
        if clock > 60:
            raise AssertionError("Test did not finish")

    # Only one keyboard tap available on each loop.
    buttons = iter(keys)
    ready = True
    shutdown_key_seen = False
    def kbhit():
        nonlocal ready
        if not ready:
            ready = True
            return False
        return True
    def getwch():
        global confirmed
        nonlocal ready, shutdown_key_seen
        ready = False
        key = next(buttons)
        if key == "!":
            raise KeyboardInterrupt
        if key == "q":
            shutdown_key_seen = True
        if key == "c":
            shutdown_key_seen = False
        if key == "d" and shutdown_key_seen:
            confirmed = True
        return key
    keyboard.kbhit = kbhit
    keyboard.getwch = getwch
    jog.time = types.SimpleNamespace(monotonic=monotonic, sleep=sleep)

    original_input = builtins.input
    builtins.input = lambda prompt: "JOG"
    output = io.StringIO()
    try:
        with contextlib.redirect_stdout(output):
            jog.jog_arm()
    finally:
        builtins.input = original_input
    result = output.getvalue()

    for phrase in expected:
        assert phrase in result, result

    if name in ["wrong_mode", "already_enabled"]:
        assert len(writes) == 0, result
    elif name == "large_start_mismatch":
        assert not any(addr == 64 and value == 1 for mid, addr, value in writes)
        assert not any(addr == 64 and value == 0 for mid, addr, value in writes)
        assert all(registers[mid][100] == 885 for mid in jog.ARM_JOINTS)
    else:
        assert confirmed
        assert all(registers[mid][64] == 0 for mid in motor_io.MOTOR_IDS)
        assert all(registers[mid][100] == 885 and registers[mid][108] == 0
                   and registers[mid][112] == 0 for mid in jog.ARM_JOINTS)
        assert not any(mid == 15 and addr != 64 for mid, addr, value in writes)
    if name == "success":
        actual_moves = [(mid, value) for mid, addr, value in writes if addr == 116][4:]
        assert actual_moves == [(13, 1868), (13, 1848)], (actual_moves, result)
    if name == "timeout":
        actual_moves = [(mid, value) for mid, addr, value in writes if addr == 116][4:]
        # Command, measured-position hold, then undo the same step.
        assert actual_moves == [(13, 1868), (13, 1848), (13, 1848)], (actual_moves, result)
    if name == "return_timeout":
        assert "PAUSED: motor 13 target 1848 actual 1867" in result, result
    print(name, "PASS")

if __name__ == "__main__":
    run_case("success", "+bqd", ["Torque ON: 14", "Torque OFF verified"])
    run_case("timeout", "++pbqd", ["PAUSED:", "Torque remains ON", "Paused. Inspect"])
    run_case("return_timeout", "+bqd", ["PAUSED:", "Torque remains ON"])
    run_case("current_fault", "+qd", ["FAULT - movement locked", "current threshold"])
    run_case("lost_enable", "qd", ["FAULT - movement locked", "mock communication error"])
    run_case("small_start_mismatch", "+bqd", ["Torque ON: 14"])
    run_case("large_start_mismatch", "", ["Startup stopped before torque activation"])
    run_case("wrong_mode", "", ["Startup stopped before torque activation"])
    run_case("already_enabled", "", ["Startup stopped before torque activation"])
    run_case("operator_interrupt", "!pqd", ["Paused by operator. Holding torque stays enabled."])
    run_case("shutdown_cancel", "qcddpqd", ["Motion unlocked", "Torque OFF verified"])
    run_case("unconfirmed_d", "dpqd", ["Torque OFF verified"])
