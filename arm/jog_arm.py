# PURPOSE: Move the real arm in small, operator-controlled steps.
# Start with motor 13 (elbow). Keep the other arm joints holding.
# Keep a stable catch support in place, hands clear, and power cutoff accessible.
# The empty gripper (motor 15) remains torque OFF.
#
# This is a first movement/calibration tool, not an XYZ controller.
# Windows terminal: tap keys without pressing Enter.

import time
import msvcrt
from serial import SerialException
from dynamixel_sdk import PortHandler, PacketHandler

# Reuse the register communication and configuration checks we already tested.
from test_motor_hold import read_register, check_response
from test_arm_sequence import write_register, inspect_and_save, read_starting_positions

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

ARM_JOINTS = [11, 12, 13, 14]
ALL_IDS = [11, 12, 13, 14, 15]
TORQUE = 64
GOAL_PWM = 100
PROFILE_ACCELERATION = 108
PROFILE_VELOCITY = 112
GOAL_POSITION = 116
PRESENT_CURRENT = 126
PRESENT_POSITION = 132

STEP_COUNTS = 20             # 20 / 4096 * 360 = 1.76 degrees
LOCAL_RANGE = 340            # About 30 degrees each way from the starting pose.
POSITION_TOLERANCE = 15      # About 1.32 degrees for coarse manual jogging.
START_TOLERANCE = 3          # Tiny encoder jitter with torque OFF.
MAX_DRIFT = 20
MAX_CURRENT = 350           # Experimental stop threshold, not a hardware limit.
MOVE_TIMEOUT = 5

# Base needs no gravity-lifting torque; increase the three pitch joints.
PWM_LIMITS = {11: 88, 12: 354, 13: 354, 14: 354}
PROFILE = {PROFILE_ACCELERATION: 1, PROFILE_VELOCITY: 5}


def check_arm(port, protocol, expected_positions, enabled_ids,
              moving_id=None, previous_goal=None):
    # Monitor every motor while we wait for a keyboard command.
    positions = {}
    currents = {}

    for motor_id in ALL_IDS:
        torque = read_register(port, protocol, motor_id, TORQUE, 1)
        hardware_error = read_register(port, protocol, motor_id, 70, 1)
        current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)

        expected_torque = 0
        if motor_id in enabled_ids:
            expected_torque = 1

        if torque != expected_torque or hardware_error != 0:
            raise RuntimeError("Unexpected torque or hardware error on motor " + str(motor_id))
        if abs(current) > MAX_CURRENT:
            raise RuntimeError("Current threshold exceeded on motor " + str(motor_id)
                               + ": raw current " + str(current))

        # The gripper is unpowered and we aren't commanding its position.
        if motor_id != 15:
            target = expected_positions[motor_id]
            minimum = target - MAX_DRIFT
            maximum = target + MAX_DRIFT
            if motor_id == moving_id:
                minimum = min(previous_goal, target) - MAX_DRIFT
                maximum = max(previous_goal, target) + MAX_DRIFT

            if position < minimum or position > maximum:
                raise RuntimeError("Unexpected position change on motor " + str(motor_id)
                                   + ": goal " + str(target) + ", present " + str(position)
                                   + ", raw current " + str(current))

        positions[motor_id] = position
        currents[motor_id] = current

    return positions, currents


def wait_until_settled(port, protocol, goals, enabled_ids,
                       moving_id=None, previous_goal=None):
    start_time = time.monotonic()
    settled_samples = 0

    while time.monotonic() - start_time < MOVE_TIMEOUT:
        response = check_arm(port, protocol, goals, enabled_ids,
                             moving_id, previous_goal)
        positions = response[0]
        all_close = True
        for motor_id in ARM_JOINTS:
            if abs(positions[motor_id] - goals[motor_id]) > POSITION_TOLERANCE:
                all_close = False

        if all_close:
            settled_samples = settled_samples + 1
        else:
            settled_samples = 0

        if settled_samples >= 3:
            print("Positions:", positions, "Current (raw):", response[1], flush=True)
            if moving_id is not None:
                error_counts = positions[moving_id] - goals[moving_id]
                print("Motor", moving_id, "position error (counts):", error_counts,
                      flush=True)
            return

        time.sleep(0.05)

    print("Last positions:", positions, "Current (raw):", response[1])
    raise RuntimeError("Arm did not reach/hold its goal. Inspect before retrying.")


def set_up_limits(port, protocol, original_settings):
    # Only change temporary RAM settings. Keep operating modes and offsets.
    for motor_id in ARM_JOINTS:
        for setting in original_settings[motor_id]:
            address = setting[0]
            size = setting[1]
            old_value = setting[2]

            if address == GOAL_PWM:
                new_value = min(old_value, PWM_LIMITS[motor_id])
                print("Motor", motor_id, "temporary Goal PWM:", new_value)
            else:
                new_value = PROFILE[address]
                if old_value != 0:
                    new_value = min(old_value, new_value)

            write_register(port, protocol, motor_id, address, size, new_value)


def match_starting_goal(port, protocol, motor_id, reference, limits):
    # With torque OFF the goal readback can follow small encoder changes.
    # Read the position again immediately before enabling this joint.
    if read_register(port, protocol, motor_id, TORQUE, 1) != 0:
        raise RuntimeError("Expected torque OFF before matching goal.")
    requested = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
    if abs(requested - reference) > START_TOLERANCE:
        raise RuntimeError("Motor shifted from its original position.")
    if requested < limits[0] or requested > limits[1]:
        raise RuntimeError("Starting goal outside allowed range.")

    raw_value = requested
    if raw_value < 0:
        raw_value = raw_value + 2 ** 32
    response = protocol.write4ByteTxRx(port, motor_id, GOAL_POSITION, raw_value)
    communication_result = response[0]
    motor_error = response[1]
    check_response(communication_result, motor_error, protocol)

    actual = read_register(port, protocol, motor_id, GOAL_POSITION, 4)
    present = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
    # Accept only tiny differences AND verify the goal is close to the
    # live encoder reading. The ordinary movement writes remain exact.
    if (abs(actual - requested) > START_TOLERANCE
            or abs(present - reference) > START_TOLERANCE
            or abs(actual - present) > START_TOLERANCE
            or actual < limits[0] or actual > limits[1]):
        raise RuntimeError("Motor " + str(motor_id) + " start mismatch: requested "
                           + str(requested) + ", goal " + str(actual)
                           + ", present " + str(present))
    print("Motor", motor_id, "matched start:", requested,
          "goal readback:", actual, "present:", present, flush=True)
    return actual


def get_jog_limits(port, protocol, start_positions):
    limits = {}
    for motor_id in ARM_JOINTS:
        start = start_positions[motor_id]
        minimum = -1048575
        maximum = 1048575

        # Motors 12 and 14 use single-turn position mode.
        if motor_id == 12 or motor_id == 14:
            if start < 0 or start > 4095:
                raise RuntimeError("Single-turn coordinate outside 0..4095.")
            minimum = read_register(port, protocol, motor_id, 52, 4)
            maximum = read_register(port, protocol, motor_id, 48, 4)

        if start < minimum or start > maximum:
            raise RuntimeError("Starting position outside electronic limits.")

        # This local window limits our first experiment; it is NOT a measured
        # mechanical travel limit. The operator still checks physical clearance.
        limits[motor_id] = [max(minimum, start - LOCAL_RANGE),
                            min(maximum, start + LOCAL_RANGE)]

    return limits


def move_one_step(port, protocol, goals, motor_id, target, limits):
    if target < limits[motor_id][0] or target > limits[motor_id][1]:
        print("Local test range reached. No movement commanded.")
        return False

    previous_goal = goals[motor_id]

    # The other three goal positions stay exactly as they were.
    write_register(port, protocol, motor_id, GOAL_POSITION, 4, target)
    goals[motor_id] = target

    print("Motor", motor_id, ":", previous_goal, "->", target, flush=True)
    wait_until_settled(port, protocol, goals, ARM_JOINTS,
                       motor_id, previous_goal)
    return True


def keyboard_control(port, protocol, goals, limits):
    selected_motor = 13
    clear_of_plate = False
    history = []
    last_status_time = time.monotonic()

    print("Elbow (13) selected. Tap + or - for one small step.")
    print("c = confirm gripper is clear of plate; then 1/2/3/4 select joints.")
    print("b = undo one step, p = print readings, q = quit at original goals.")
    print("Ctrl+C = stop and disable torque. Keep catch support in place.")

    while True:
        response = check_arm(port, protocol, goals, ARM_JOINTS)
        positions = response[0]
        currents = response[1]

        # Show feedback during the hold, even if no key is pressed.
        if time.monotonic() - last_status_time >= 2:
            print("Holding:", positions, "Current (raw):", currents, flush=True)
            last_status_time = time.monotonic()

        if msvcrt.kbhit() == False:
            time.sleep(0.05)
            continue

        key = msvcrt.getwch().lower()

        if key == "c":
            clear_of_plate = True
            print("Other joints unlocked. Check clearance before each step.")

        elif key in ["1", "2", "3", "4"]:
            new_motor = 10 + int(key)
            if new_motor != 13 and clear_of_plate == False:
                print("Lift gripper clear first and press c.")
            else:
                selected_motor = new_motor
                print("Selected motor", selected_motor)

        elif key in ["+", "=", "-"]:
            change = STEP_COUNTS
            if key == "-":
                change = -STEP_COUNTS
            old_goal = goals[selected_motor]
            new_goal = old_goal + change

            moved = move_one_step(port, protocol, goals, selected_motor,
                                  new_goal, limits)
            if moved:
                history.append([selected_motor, old_goal])

        elif key == "b":
            if len(history) == 0:
                print("Already at starting goals.")
            else:
                last_move = history[-1]
                motor_id = last_move[0]
                old_goal = last_move[1]
                moved = move_one_step(port, protocol, goals, motor_id,
                                      old_goal, limits)
                if moved:
                    history.pop()
                if len(history) == 0:
                    clear_of_plate = False
                    selected_motor = 13
                    print("Returned along original path. Elbow selected.")

        elif key == "p":
            print("Positions:", positions, "Current (raw):", response[1])

        elif key == "q":
            if len(history) == 0:
                print("Original goals restored. Disabling torque.")
                return
            print("Press b to undo each move until the arm is resting again.")
            print("Ctrl+C stops immediately; the catch support must be in place.")

        # Discard queued keys to avoid several unwanted movements after a tap.
        while msvcrt.kbhit():
            msvcrt.getwch()


def stop_and_restore(port, protocol, original_settings):
    all_off = True

    # Try every joint even if one reply fails.
    for motor_id in ALL_IDS:
        try:
            write_register(port, protocol, motor_id, TORQUE, 1, 0)
        except (RuntimeError, SerialException, OSError) as error:
            print("Torque OFF not confirmed motor", motor_id, error)
            all_off = False

    if all_off == False:
        print("CUT 12 V NOW: torque OFF not verified on every motor.")
        return

    print("Torque OFF verified on all motors.")
    for motor_id in ARM_JOINTS:
        for setting in original_settings[motor_id]:
            write_register(port, protocol, motor_id,
                           setting[0], setting[1], setting[2])
    print("Original PWM and profile settings restored.")


def jog_arm():
    print("Secure the base. Empty gripper. Independent catch support stays in place.")
    print("Start in a comfortable supported pose with clearance for a tiny elbow motion.")
    print("Do not jog into the plate or a mechanical stop. Hands clear; cutoff ready.")
    if input("Type JOG to enable controlled movement: ") != "JOG":
        return

    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)
    port_open = False

    try:
        port_open = port.openPort()
        if port_open == False or port.setBaudRate(BAUD_RATE) == False:
            raise RuntimeError("Could not open/configure port.")

        original_settings = inspect_and_save(port, protocol)
        goals = read_starting_positions(port, protocol)
        limits = get_jog_limits(port, protocol, goals)
        print("Starting positions:", goals)

        try:
            set_up_limits(port, protocol, original_settings)
            enabled_ids = []
            for motor_id in ARM_JOINTS:
                response = check_arm(port, protocol, goals, enabled_ids)
                fresh_positions = response[0]
                for joint_id in ARM_JOINTS:
                    tolerance = START_TOLERANCE
                    if joint_id in enabled_ids:
                        tolerance = POSITION_TOLERANCE
                    if abs(fresh_positions[joint_id] - goals[joint_id]) > tolerance:
                        raise RuntimeError("Arm shifted while enabling torque.")

                # Refresh each goal immediately before its own torque enable.
                matched_goal = match_starting_goal(
                    port, protocol, motor_id, goals[motor_id], limits[motor_id]
                )
                goals[motor_id] = matched_goal
                write_register(port, protocol, motor_id, TORQUE, 1, 1)
                enabled_ids.append(motor_id)

                # Confirm the goal stayed near the starting pose after enable.
                active_goal = read_register(port, protocol, motor_id, GOAL_POSITION, 4)
                if (abs(active_goal - matched_goal) > START_TOLERANCE
                        or active_goal < limits[motor_id][0]
                        or active_goal > limits[motor_id][1]):
                    raise RuntimeError("Goal changed unexpectedly on torque enable.")
                goals[motor_id] = active_goal
                check_arm(port, protocol, goals, enabled_ids)
                print("Torque ON:", motor_id, flush=True)

            wait_until_settled(port, protocol, goals, enabled_ids)
            keyboard_control(port, protocol, goals, limits)

        finally:
            stop_and_restore(port, protocol, original_settings)

    except KeyboardInterrupt:
        print("Stopped by operator. Verify torque OFF.")
    except (RuntimeError, SerialException, OSError) as error:
        print("Test stopped:", error)
        print("If torque OFF was not confirmed, cut power.")
    finally:
        if port_open:
            port.closePort()


if __name__ == "__main__":
    jog_arm()
