# PURPOSE:
# Hold the current arm pose, move one motor at a time, and return to
# the original pose after each move. Keep holding until Ctrl+C.
#
# An independent support must remain in place throughout the test.
# The support must safely catch the arm if torque or power is lost,
# and must not obstruct the tiny joint movements. Keep hands clear.
# The arm must already be in a suitable pose. This is not a homing routine.

import time
from serial import SerialException
from dynamixel_sdk import PortHandler, PacketHandler
from test_motor_hold import read_register, check_response

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

MOTOR_IDS = [11, 12, 13, 14, 15]
EXPECTED_MODES = [4, 3, 4, 3, 5]
EXPECTED_OFFSETS = [1999, 0, -1098, 0, 0]

TORQUE_ENABLE = 64
GOAL_PWM = 100
GOAL_CURRENT = 102
PROFILE_ACCELERATION = 108
PROFILE_VELOCITY = 112
GOAL_POSITION = 116
PRESENT_CURRENT = 126
PRESENT_POSITION = 132

# Small experimental limits, not safety-rated specifications.
TEST_PWM = 88
TEST_GRIPPER_CURRENT = 75
TEST_ACCELERATION = 1
TEST_VELOCITY = 5
MOVE_COUNTS = 20
POSITION_TOLERANCE = 5
MAX_DRIFT = 15
MAX_CURRENT = 200
MOVE_TIMEOUT = 3


def write_register(port, protocol, motor_id, address, size, value):
    # Only these temporary RAM registers may be changed.
    if address not in [TORQUE_ENABLE, GOAL_PWM, GOAL_CURRENT,
                       PROFILE_ACCELERATION, PROFILE_VELOCITY, GOAL_POSITION]:
        raise RuntimeError("Unexpected write address.")
    if address == GOAL_CURRENT and motor_id != 15:
        raise RuntimeError("Goal current may only be set on the gripper.")

    if size == 1:
        response = protocol.write1ByteTxRx(port, motor_id, address, value)
    elif size == 2:
        response = protocol.write2ByteTxRx(port, motor_id, address, value)
    else:
        raw_value = value
        if raw_value < 0:
            raw_value = raw_value + 2 ** 32
        response = protocol.write4ByteTxRx(port, motor_id, address, raw_value)

    communication_result = response[0]
    motor_error = response[1]
    check_response(communication_result, motor_error, protocol)

    actual_value = read_register(port, protocol, motor_id, address, size)
    if actual_value != value:
        # Show the exact register and both values so we can diagnose a mismatch.
        raise RuntimeError(
            "Write verification failed for motor " + str(motor_id)
            + ", register " + str(address)
            + ": requested " + str(value)
            + ", read back " + str(actual_value)
        )


def read_starting_positions(port, protocol):
    # A dictionary associates each motor ID with that motor's position.
    positions = {}
    for motor_id in MOTOR_IDS:
        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
        positions[motor_id] = position
    return positions


def inspect_and_save(port, protocol):
    original_settings = {}
    for index in range(len(MOTOR_IDS)):
        motor_id = MOTOR_IDS[index]
        model = read_register(port, protocol, motor_id, 0, 2)
        drive_mode = read_register(port, protocol, motor_id, 10, 1)
        operating_mode = read_register(port, protocol, motor_id, 11, 1)
        secondary_id = read_register(port, protocol, motor_id, 12, 1)
        offset = read_register(port, protocol, motor_id, 20, 4)
        if offset >= 2 ** 31:
            offset = offset - 2 ** 32

        if (model != 1020 or drive_mode != 0
                or operating_mode != EXPECTED_MODES[index]
                or offset != EXPECTED_OFFSETS[index] or secondary_id != 255):
            raise RuntimeError("Configuration differs from inspection: " + str(motor_id))

        if read_register(port, protocol, motor_id, TORQUE_ENABLE, 1) != 0:
            raise RuntimeError("All motors must start with torque OFF.")
        if read_register(port, protocol, motor_id, 70, 1) != 0:
            raise RuntimeError("Motor hardware error.")
        if read_register(port, protocol, motor_id, 98, 1) != 0:
            raise RuntimeError("Unexpected bus watchdog setting.")
        if read_register(port, protocol, motor_id, 68, 1) != 2:
            raise RuntimeError("Unexpected status return level.")

        settings = [
            [GOAL_PWM, 2, TEST_PWM],
            [PROFILE_ACCELERATION, 4, TEST_ACCELERATION],
            [PROFILE_VELOCITY, 4, TEST_VELOCITY],
        ]
        if motor_id == 15:
            settings.append([GOAL_CURRENT, 2, TEST_GRIPPER_CURRENT])

        original_settings[motor_id] = []
        for setting in settings:
            address = setting[0]
            size = setting[1]
            old_value = read_register(port, protocol, motor_id, address, size)
            if address == GOAL_PWM or address == GOAL_CURRENT:
                if old_value <= 0:
                    raise RuntimeError("Unexpected original PWM or current limit.")
            original_settings[motor_id].append([address, size, old_value, setting[2]])

    return original_settings


def check_travel(port, protocol, start_positions):
    # Check electronic position limits. Physical clearance must also be checked.
    for index in range(len(MOTOR_IDS)):
        motor_id = MOTOR_IDS[index]
        start = start_positions[motor_id]
        minimum = -1048575
        maximum = 1048575
        if EXPECTED_MODES[index] == 3:
            minimum = read_register(port, protocol, motor_id, 52, 4)
            maximum = read_register(port, protocol, motor_id, 48, 4)
            # Mode 3 can reset the position to a single revolution on torque ON.
            if start < 0 or start > 4095:
                raise RuntimeError("Single-turn position not in one revolution.")

        if start - MAX_DRIFT < minimum or start + MOVE_COUNTS + MAX_DRIFT > maximum:
            raise RuntimeError("Insufficient electronic travel for motor " + str(motor_id))


def observe(port, protocol, start_positions, enabled_ids, moving_id=None):
    # Read ALL motors, even while only one motor is moving.
    # This detects an uncommanded joint drifting away from the starting pose.
    positions = {}
    currents = {}
    for motor_id in MOTOR_IDS:
        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
        current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
        torque = read_register(port, protocol, motor_id, TORQUE_ENABLE, 1)
        hardware_error = read_register(port, protocol, motor_id, 70, 1)
        expected_torque = 0
        if motor_id in enabled_ids:
            expected_torque = 1

        if torque != expected_torque or hardware_error != 0:
            raise RuntimeError("Unexpected torque or hardware error: " + str(motor_id))
        if abs(current) > MAX_CURRENT:
            raise RuntimeError("Current monitoring limit reached: " + str(motor_id))

        change = position - start_positions[motor_id]
        maximum_change = MAX_DRIFT
        if motor_id == moving_id:
            maximum_change = MOVE_COUNTS + MAX_DRIFT
        if change < -MAX_DRIFT or change > maximum_change:
            raise RuntimeError("Unexpected position change: " + str(motor_id))

        positions[motor_id] = position
        currents[motor_id] = current

    return positions, currents


def wait_for_pose(port, protocol, start_positions, enabled_ids,
                  target_positions, moving_id=None, seconds=MOVE_TIMEOUT):
    # Require three consecutive samples close to ALL their targets.
    end_time = time.monotonic() + seconds
    settled_samples = 0
    while time.monotonic() < end_time:
        response = observe(port, protocol, start_positions, enabled_ids, moving_id)
        positions = response[0]
        currents = response[1]

        all_close = True
        for motor_id in MOTOR_IDS:
            error = abs(target_positions[motor_id] - positions[motor_id])
            if error > POSITION_TOLERANCE:
                all_close = False

        if all_close:
            settled_samples = settled_samples + 1
        else:
            settled_samples = 0

        if settled_samples >= 3:
            print("Positions:", positions, "Current (raw):", currents)
            return

        time.sleep(0.1)

    print("Last measured positions:", positions, "Current (raw):", currents)
    raise RuntimeError("Pose did not settle. Do not increase PWM automatically.")


def hold_pose(port, protocol, start_positions, enabled_ids, seconds=None):
    # seconds=None means keep monitoring until the operator presses Ctrl+C.
    start_time = time.monotonic()
    last_print = start_time - 1
    while seconds is None or time.monotonic() - start_time < seconds:
        response = observe(port, protocol, start_positions, enabled_ids)
        positions = response[0]
        currents = response[1]

        for motor_id in MOTOR_IDS:
            error = abs(start_positions[motor_id] - positions[motor_id])
            if error > POSITION_TOLERANCE:
                raise RuntimeError("Motor could not maintain its pose: " + str(motor_id))

        if time.monotonic() - last_print >= 1:
            print("Holding:", positions, "Current (raw):", currents, flush=True)
            last_print = time.monotonic()

        time.sleep(0.1)


def clean_up(port, protocol, original_settings):
    # Attempt torque OFF on every motor even if an individual reply fails.
    # Only restore the original limits after all five motors are verified OFF.
    all_off = True
    for motor_id in MOTOR_IDS:
        try:
            write_register(port, protocol, motor_id, TORQUE_ENABLE, 1, 0)
        except (RuntimeError, SerialException, OSError) as error:
            print("Torque OFF failed for", motor_id, error)
            all_off = False

    if all_off == False:
        print("CUT 12 V NOW: torque OFF could not be confirmed on all motors.")
        return

    print("All five motors: torque OFF verified.")
    for motor_id in MOTOR_IDS:
        for setting in original_settings[motor_id]:
            address = setting[0]
            size = setting[1]
            old_value = setting[2]
            write_register(port, protocol, motor_id, address, size, old_value)
    print("Original PWM, current and profile settings restored.")
    # Last goal positions are intentionally retained with torque OFF.


def test_arm_sequence():
    print("First position the arm with torque OFF in a safe supported pose.")
    print("All five joints need clear travel in BOTH directions, including empty gripper.")
    print("Keep an independent catch/support in place even during motion and shutdown.")
    print("Do not reach into the arm while powered. Keep the power cutoff accessible.")
    confirmation = input("Type TEST if these conditions are met, or Enter to cancel: ")
    if confirmation != "TEST":
        print("Cancelled; no motor writes.")
        return

    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)
    port_opened = False

    try:
        port_opened = port.openPort()
        if port_opened == False or port.setBaudRate(BAUD_RATE) == False:
            raise RuntimeError("Could not open/configure port.")

        original_settings = inspect_and_save(port, protocol)
        start_positions = read_starting_positions(port, protocol)
        check_travel(port, protocol, start_positions)
        print("Starting positions:", start_positions)

        # Once we begin writing, ALWAYS attempt cleanup, even after errors.
        try:
            # 1. Limit output and match each goal to its current position.
            for motor_id in MOTOR_IDS:
                for setting in original_settings[motor_id]:
                    address = setting[0]
                    size = setting[1]
                    old_value = setting[2]
                    test_value = setting[3]
                    if old_value != 0:
                        test_value = min(old_value, test_value)
                    write_register(port, protocol, motor_id, address, size, test_value)

                write_register(port, protocol, motor_id, GOAL_POSITION, 4,
                               start_positions[motor_id])

            # 2. Enable torque one motor at a time with goals already matched.
            enabled_ids = []
            for motor_id in MOTOR_IDS:
                positions = read_starting_positions(port, protocol)
                for joint_id in MOTOR_IDS:
                    if abs(positions[joint_id] - start_positions[joint_id]) > 2:
                        raise RuntimeError("Arm shifted during torque setup.")
                observe(port, protocol, start_positions, enabled_ids)

                write_register(port, protocol, motor_id, TORQUE_ENABLE, 1, 1)
                enabled_ids.append(motor_id)
                observe(port, protocol, start_positions, enabled_ids)
                print("Torque ON:", motor_id)

            print("Holding initial pose for 3 seconds.")
            wait_for_pose(port, protocol, start_positions, enabled_ids, start_positions)
            hold_pose(port, protocol, start_positions, enabled_ids, seconds=3)

            # 3. Move only ONE joint, then return it to its saved starting angle.
            # The other four motors remain enabled at their original goals.
            for motor_id in MOTOR_IDS:
                original_position = start_positions[motor_id]
                target_position = original_position + MOVE_COUNTS
                targets = start_positions.copy()
                targets[motor_id] = target_position

                print("Testing motor", motor_id, ":", original_position, "->", target_position)
                write_register(port, protocol, motor_id, GOAL_POSITION, 4, target_position)
                wait_for_pose(port, protocol, start_positions, enabled_ids, targets, motor_id)

                print("Returning motor", motor_id, "to", original_position)
                write_register(port, protocol, motor_id, GOAL_POSITION, 4, original_position)
                wait_for_pose(port, protocol, start_positions, enabled_ids, start_positions, motor_id)
                print("Motor", motor_id, "out-and-back test passed.")

            # 4. Every goal is back at the start. Keep all joints holding.
            print("ALL FIVE MOVEMENT TESTS PASSED. Returning to original pose verified.")
            print("Final monitored hold. Keep the support in place. Ctrl+C ends the hold and disables torque.")
            hold_pose(port, protocol, start_positions, enabled_ids)

        finally:
            clean_up(port, protocol, original_settings)

    except KeyboardInterrupt:
        print("Operator stopped the test. Check that torque OFF was verified.")
    except (RuntimeError, SerialException, OSError) as error:
        print("Test stopped:", error)
        print("If torque OFF wasn't confirmed, cut power. Re-inspect before retrying.")
    finally:
        if port_opened:
            port.closePort()


if __name__ == "__main__":
    test_arm_sequence()
