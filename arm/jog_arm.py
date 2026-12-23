# Keyboard control for the four arm joints.
# Ordinary movement timeout => pause at the measured pose, KEEP torque on.
# Serious fault => no further jog commands; report the fault and keep reading.
# ONLY an explicit Q then D requests torque OFF. A hardware/power fault can
# remove torque regardless of Python, so an independent catch is essential.

import time
import msvcrt
from dynamixel_sdk import PortHandler, PacketHandler
from motor_io import (
    PORT_NAME, BAUD_RATE, PROTOCOL_VERSION, ARM_JOINTS, ALL_IDS,
    TORQUE, GOAL_POSITION, PRESENT_POSITION, PRESENT_CURRENT, START_TOLERANCE,
    read_register, write_register, inspect_and_save, read_starting_positions,
    get_jog_limits, set_up_limits, match_starting_goal, restore_settings,
    supported_shutdown,
)

STEP_COUNTS = 20
POSITION_TOLERANCE = 15
MAX_DRIFT = 20
MAX_CURRENT = 350
MOVE_TIMEOUT = 5


def check_arm(port, protocol, goals, enabled_ids, moving_id=None, old_goal=None):
    # Read all five motors. Only the selected joint may follow a changing goal.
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
            raise RuntimeError("Motor " + str(motor_id) + " torque/hardware fault.")
        if abs(current) > MAX_CURRENT:
            raise RuntimeError("Motor " + str(motor_id) + " current threshold: " + str(current))

        if motor_id in ARM_JOINTS:
            minimum = goals[motor_id] - MAX_DRIFT
            maximum = goals[motor_id] + MAX_DRIFT
            if motor_id == moving_id:
                minimum = min(old_goal, goals[motor_id]) - MAX_DRIFT
                maximum = max(old_goal, goals[motor_id]) + MAX_DRIFT

            if position < minimum or position > maximum:
                raise RuntimeError("Motor " + str(motor_id) + " unexpected position "
                                   + str(position) + ", goal " + str(goals[motor_id]))

        positions[motor_id] = position
        currents[motor_id] = current

    return positions, currents


def wait_for_goal(port, protocol, goals, enabled_ids, moving_id=None, old_goal=None):
    # False means ordinary timeout; a communication/hardware fault raises an error.
    end_time = time.monotonic() + MOVE_TIMEOUT
    close_samples = 0

    while time.monotonic() < end_time:
        response = check_arm(port, protocol, goals, enabled_ids, moving_id, old_goal)
        positions = response[0]
        all_close = True
        for motor_id in ARM_JOINTS:
            if abs(positions[motor_id] - goals[motor_id]) > POSITION_TOLERANCE:
                all_close = False

        if all_close:
            close_samples = close_samples + 1
        else:
            close_samples = 0

        if close_samples >= 3:
            print("Positions:", positions, "Current (raw):", response[1], flush=True)
            return True

        time.sleep(0.05)

    return False


def move_joint(port, protocol, goals, motor_id, target, limits):
    # One jog command changes ONE goal. It never changes Torque Enable.
    if target < limits[motor_id][0] or target > limits[motor_id][1]:
        print("Local test range reached. No command sent.")
        return "rejected"

    old_goal = goals[motor_id]
    write_register(port, protocol, motor_id, GOAL_POSITION, 4, target)
    goals[motor_id] = target
    print("Motor", motor_id, ":", old_goal, "->", target, flush=True)

    try:
        reached = wait_for_goal(port, protocol, goals, ARM_JOINTS, motor_id, old_goal)
    except KeyboardInterrupt:
        reached = False
        print("Operator requested pause during motion.")

    if reached:
        return "complete"

    # The timeout itself is NOT a reason to release the arm.
    # First verify the live feedback and the bounded motion envelope.
    response = check_arm(port, protocol, goals, ARM_JOINTS, motor_id, old_goal)
    actual = response[0][motor_id]

    if actual < limits[motor_id][0] or actual > limits[motor_id][1]:
        raise RuntimeError("Cannot hold: measured position outside local range.")

    print("PAUSED: motor", motor_id, "target", target, "actual", actual, flush=True)
    # Stop trying to reach the missed target by asking this joint to hold its
    # measured position. Keep the other three goals and torque states unchanged.
    # If feedback/write fails, the fault monitor handles it instead.
    write_register(port, protocol, motor_id, GOAL_POSITION, 4, actual)
    goals[motor_id] = actual
    check_arm(port, protocol, goals, ARM_JOINTS)
    print("Hold requested at measured position. Torque remains ON.")
    print("Check clearance. B = undo if clear, C = resume, P = read, Q = shutdown request.")
    return "paused"


def read_key():
    if msvcrt.kbhit() == False:
        return ""
    key = msvcrt.getwch().lower()
    # Discard repeated/queued keystrokes, so each command needs a fresh tap.
    while msvcrt.kbhit():
        msvcrt.getwch()
    return key


def keyboard_control(port, protocol, goals, limits, original_settings):
    selected = 13
    history = []
    clear_of_plate = False
    paused = False
    shutdown_requested = False
    last_print = time.monotonic() - 2

    print("Motor 13 selected. + / - = 20 counts.")
    print("C = confirm clearance/resume; 1/2/3/4 = select joints; B = undo; P = readings.")
    print("Q requests shutdown. D confirms ONLY when the arm is physically supported.")
    print("Ctrl+C pauses; it no longer means torque OFF. Power cutoff for an emergency.")

    while True:
        response = check_arm(port, protocol, goals, ARM_JOINTS)
        if time.monotonic() - last_print >= 2:
            print("Holding:", response[0], "Current (raw):", response[1], flush=True)
            last_print = time.monotonic()

        try:
            key = read_key()
        except KeyboardInterrupt:
            paused = True
            print("Paused by operator. Holding torque stays enabled.")
            continue

        if key == "q":
            shutdown_requested = True
            print("Shutdown requested. Torque is STILL ON.")
            print("When a stable support bears the arm's weight, press D to disable torque.")
            print("Press C to cancel shutdown after confirming clearance.")

        elif key == "d" and shutdown_requested:
            return supported_shutdown(port, protocol, original_settings)

        elif key == "p":
            print("Positions:", response[0], "Current (raw):", response[1])

        elif key == "c":
            shutdown_requested = False
            clear_of_plate = True
            paused = False
            print("Motion unlocked. Check the path before every jog.")

        elif shutdown_requested:
            if key != "":
                print("Awaiting D (supported shutdown) or C (cancel).")

        elif key in ["1", "2", "3", "4"]:
            requested = 10 + int(key)
            if requested == 13 or clear_of_plate:
                selected = requested
                print("Selected motor", selected)
            else:
                print("Lift clear of plate first; then press C.")

        elif key in ["+", "=", "-"]:
            if paused:
                print("Paused. Inspect, then C to resume, or B to undo if clear.")
                continue
            change = STEP_COUNTS
            if key == "-":
                change = -STEP_COUNTS
            previous = goals[selected]
            result = move_joint(port, protocol, goals, selected, previous + change, limits)
            if result != "rejected":
                history.append([selected, previous])
            if result == "paused":
                paused = True

        elif key == "b":
            if len(history) == 0:
                print("Already at starting goals.")
            else:
                last_move = history[-1]
                result = move_joint(port, protocol, goals, last_move[0], last_move[1], limits)
                if result == "complete":
                    history.pop()
                if result == "paused":
                    paused = True
                if len(history) == 0:
                    clear_of_plate = False
                    selected = 13
                    print("Returned along the commanded path. Check physical support.")

        time.sleep(0.05)


def fault_monitor(port, protocol, original_settings, error):
    # No automatic collective torque release, no re-enable and no movement
    # writes after a hard fault. A hardware fault may already have removed torque.
    print("FAULT - movement locked:", error, flush=True)
    print("Torque may still be ON. Keep hands clear and the catch in place.")
    print("The last commanded goal may still be active. If motion is unexpected,")
    print("a motor is stalled/heating, or force is unsafe, cut 12 V with the catch in place.")
    print("Q then D requests torque OFF only after the arm is supported.")
    shutdown_requested = False
    last_print = time.monotonic() - 2

    while True:
        try:
            if time.monotonic() - last_print >= 2:
                for motor_id in ALL_IDS:
                    try:
                        torque = read_register(port, protocol, motor_id, TORQUE, 1)
                        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
                        current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
                        print("Motor", motor_id, "torque", torque, "position", position,
                              "current (raw)", current, flush=True)
                    except Exception as read_error:
                        print("Motor", motor_id, "feedback unavailable:", read_error, flush=True)
                last_print = time.monotonic()

            key = read_key()
            if key == "q":
                shutdown_requested = True
                print("When securely supported, press D to release torque.")
            elif key == "d" and shutdown_requested:
                return supported_shutdown(port, protocol, original_settings)
            elif key != "":
                print("Motion stays locked after a fault. Q then D for supported shutdown.")
            time.sleep(0.1)
        except KeyboardInterrupt:
            print("FAULT: torque state may be active. Q then D when supported.")


def jog_arm():
    print("Secure the base; inspect the arm after any fall; empty gripper.")
    print("Keep a stable independent catch under the arm, allowing tiny movements.")
    print("The support is needed even if torque is on: a power/fault event may release it.")
    if input("Type JOG to start from a supported pose: ") != "JOG":
        return

    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)
    port_open = False
    settings = None
    setup_started = False
    torque_possible = False
    off_verified = False

    try:
        port_open = port.openPort()
        if port_open == False or port.setBaudRate(BAUD_RATE) == False:
            raise RuntimeError("Could not open/configure port.")

        settings = inspect_and_save(port, protocol)
        goals = read_starting_positions(port, protocol)
        limits = get_jog_limits(port, protocol, goals)
        print("Starting positions:", goals)

        setup_started = True
        set_up_limits(port, protocol, settings)
        enabled = []
        for motor_id in ARM_JOINTS:
            response = check_arm(port, protocol, goals, enabled)
            for joint_id in ARM_JOINTS:
                tolerance = START_TOLERANCE
                if joint_id in enabled:
                    tolerance = POSITION_TOLERANCE
                if abs(response[0][joint_id] - goals[joint_id]) > tolerance:
                    raise RuntimeError("Joint shifted during initialization.")

            matched = match_starting_goal(port, protocol, motor_id,
                                          goals[motor_id], limits[motor_id])
            goals[motor_id] = matched
            # Even a lost reply may mean the enable command reached the hardware.
            torque_possible = True
            write_register(port, protocol, motor_id, TORQUE, 1, 1)
            enabled.append(motor_id)
            active_goal = read_register(port, protocol, motor_id, GOAL_POSITION, 4)
            if (abs(active_goal - matched) > START_TOLERANCE
                    or active_goal < limits[motor_id][0]
                    or active_goal > limits[motor_id][1]):
                raise RuntimeError("Goal changed unexpectedly on torque enable.")
            goals[motor_id] = active_goal
            check_arm(port, protocol, goals, enabled)
            print("Torque ON:", motor_id, flush=True)

        if wait_for_goal(port, protocol, goals, enabled) == False:
            raise RuntimeError("Initial pose did not settle.")
        off_verified = keyboard_control(port, protocol, goals, limits, settings)

    except (Exception, KeyboardInterrupt) as error:
        if torque_possible:
            off_verified = fault_monitor(port, protocol, settings, error)
        else:
            print("Startup stopped before torque activation:", error)
            if setup_started:
                try:
                    restore_settings(port, protocol, settings)
                except Exception as restore_error:
                    print("Settings restoration incomplete:", restore_error)
    finally:
        # Closing the serial port is NOT the same as disabling torque.
        # Do not put torque-off commands here: that caused the previous fall.
        if torque_possible and off_verified == False:
            print("WARNING: Torque OFF not verified. Physically support arm and cut power if needed.")
        if port_open:
            port.closePort()


if __name__ == "__main__":
    jog_arm()
