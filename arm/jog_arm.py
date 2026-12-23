# PURPOSE: move the real arm in small steps with the keyboard.
#
# THE MOST IMPORTANT RULE IN THIS FILE:
#   Torque is what holds the arm up. Torque OFF = the arm FALLS.
#   So the program NEVER turns torque off by itself. Only YOU can, in two ways:
#     q       = normal finish. Asks you to support the arm and type RELEASE.
#     Ctrl+C  = EMERGENCY. Torque off right away, no questions. The arm FALLS.
#
# If something goes wrong, the program prints a warning and keeps HOLDING.
# Even if this program crashes, each motor keeps holding its last goal by itself,
# because the control loop runs inside the motor, not on the computer.
#
# If Ctrl+C doesn't work (frozen program, unplugged USB): unplug the 12 V.
#
# Run from the project folder (Windows):  python arm/jog_arm.py

import signal
import time
import msvcrt                      # Windows only: reads a key without pressing Enter
from serial import SerialException
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# ---------- Connection ----------
PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

# ---------- Motors ----------
ARM_JOINTS = [11, 12, 13, 14]      # base, shoulder, elbow, wrist (gripper 15 is not used here)
ALL_MOTORS = [11, 12, 13, 14, 15]   # the emergency stop turns off all five
JOINT_NAMES = {11: "base", 12: "shoulder", 13: "elbow", 14: "wrist"}

# ---------- Register addresses inside each motor ----------
MAX_POSITION_LIMIT = 48
MIN_POSITION_LIMIT = 52
TORQUE_ENABLE = 64
HARDWARE_ERROR = 70
POSITION_P_GAIN = 84
GOAL_PWM = 100
PROFILE_ACCELERATION = 108
PROFILE_VELOCITY = 112
GOAL_POSITION = 116
PRESENT_CURRENT = 126
PRESENT_POSITION = 132
TEMPERATURE = 146

# ---------- Movement settings ----------
STEP_COUNTS = 20                   # one key press = 20 counts = about 1.76 degrees
LOCAL_RANGE = 340                  # stay within about 30 degrees of the starting pose
PWM_LIMITS = {11: 88, 12: 354, 13: 354, 14: 354}    # same ceilings as before
SLOW_ACCELERATION = 1
SLOW_VELOCITY = 5                  # about 1.1 RPM

# ---------- Problem limits ----------
MAX_CURRENT = 350                  # raw units, about 0.94 A: probably pushing on something
MAX_POSITION_ERROR = 60            # counts, about 5 degrees: more than normal gravity sag
MAX_TEMPERATURE = 60               # degrees C: warn early (the motor's own limit is higher)
MOVE_TIMEOUT = 5                   # seconds


# =====================================================================
#  Talking to the motors
# =====================================================================

def read_register(port, protocol, motor_id, address, size):
    # Reads one register. Tries 5 times, because one lost message on the
    # cable is normal and must never be treated as an emergency.
    for attempt in range(5):
        if size == 1:
            response = protocol.read1ByteTxRx(port, motor_id, address)
        elif size == 2:
            response = protocol.read2ByteTxRx(port, motor_id, address)
        else:
            response = protocol.read4ByteTxRx(port, motor_id, address)

        value = response[0]
        communication_result = response[1]

        if communication_result == COMM_SUCCESS:
            # Position, current and PWM can be negative, but arrive as big positive numbers.
            if address in [GOAL_POSITION, PRESENT_POSITION] and value >= 2 ** 31:
                value = value - 2 ** 32
            if address == PRESENT_CURRENT and value >= 2 ** 15:
                value = value - 2 ** 16
            return value

        reset_connection(port)

    raise RuntimeError("No answer from motor " + str(motor_id))


def write_register(port, protocol, motor_id, address, size, value):
    # Writes one register. Writing the same value twice is harmless, so it can retry too.
    raw_value = value
    if raw_value < 0:
        raw_value = raw_value + 2 ** 32

    for attempt in range(5):
        if size == 1:
            response = protocol.write1ByteTxRx(port, motor_id, address, raw_value)
        elif size == 2:
            response = protocol.write2ByteTxRx(port, motor_id, address, raw_value)
        else:
            response = protocol.write4ByteTxRx(port, motor_id, address, raw_value)

        communication_result = response[0]
        motor_error = response[1]

        if communication_result == COMM_SUCCESS:
            # Error value 128 only means "check the hardware error register",
            # which find_problems() does. Any other error means the write was refused.
            if motor_error != 0 and motor_error != 128:
                raise RuntimeError("Motor " + str(motor_id) + " refused a write to register "
                                   + str(address))
            return

        reset_connection(port)

    raise RuntimeError("No answer from motor " + str(motor_id))


def reset_connection(port):
    # Clears a half-finished message (for example after Ctrl+C) so we can try again.
    port.is_using = False
    time.sleep(0.02)
    port.clearPort()


# =====================================================================
#  Looking at the arm
# =====================================================================

def read_positions(port, protocol):
    positions = {}
    for motor_id in ARM_JOINTS:
        positions[motor_id] = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
    return positions


def print_readings(port, protocol, goals):
    for motor_id in ARM_JOINTS:
        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
        current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
        temperature = read_register(port, protocol, motor_id, TEMPERATURE, 1)
        print("  ", motor_id, JOINT_NAMES[motor_id],
              "| goal", goals[motor_id],
              "| position", position,
              "| error", position - goals[motor_id],
              "| current", current,
              "| temp", temperature, "C")


def find_problems(port, protocol, goals):
    # Returns a list of problems in plain words. An empty list means all is well.
    # It only REPORTS. It never turns anything off.
    problems = []
    for motor_id in ARM_JOINTS:
        name = str(motor_id) + " (" + JOINT_NAMES[motor_id] + ")"

        if read_register(port, protocol, motor_id, HARDWARE_ERROR, 1) != 0:
            problems.append("motor " + name + " reports a hardware error")

        if read_register(port, protocol, motor_id, TORQUE_ENABLE, 1) == 0:
            problems.append("motor " + name + " is NOT holding. SUPPORT THE ARM NOW")

        if abs(read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)) > MAX_CURRENT:
            problems.append("motor " + name + " is using too much current")

        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
        if abs(position - goals[motor_id]) > MAX_POSITION_ERROR:
            problems.append("motor " + name + " is far from its goal")

        if read_register(port, protocol, motor_id, TEMPERATURE, 1) >= MAX_TEMPERATURE:
            problems.append("motor " + name + " is getting hot")

    return problems


# =====================================================================
#  Starting: make the arm hold where it is
# =====================================================================

def start_holding(port, protocol):
    # Turns torque on, joint by joint, without the arm jumping.
    # Returns the goal position of each joint.
    # Also works if the arm is ALREADY holding from an earlier run.

    # Check every motor BEFORE enabling any of them.
    for motor_id in ARM_JOINTS:
        if read_register(port, protocol, motor_id, HARDWARE_ERROR, 1) != 0:
            raise RuntimeError("Motor " + str(motor_id)
                               + " has a hardware error. Inspect it before using the arm.")

    goals = {}
    for motor_id in ARM_JOINTS:
        write_register(port, protocol, motor_id, GOAL_PWM, 2, PWM_LIMITS[motor_id])
        write_register(port, protocol, motor_id, PROFILE_ACCELERATION, 4, SLOW_ACCELERATION)
        write_register(port, protocol, motor_id, PROFILE_VELOCITY, 4, SLOW_VELOCITY)

        if read_register(port, protocol, motor_id, TORQUE_ENABLE, 1) == 0:
            # Goal = where the joint already is, so it holds instead of jumping.
            position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
            write_register(port, protocol, motor_id, GOAL_POSITION, 4, position)

            goal = read_register(port, protocol, motor_id, GOAL_POSITION, 4)
            if abs(goal - position) > 5:
                raise RuntimeError("Motor " + str(motor_id) + " did not accept its starting goal.")
            write_register(port, protocol, motor_id, TORQUE_ENABLE, 1, 1)

        goals[motor_id] = read_register(port, protocol, motor_id, GOAL_POSITION, 4)
        gain = read_register(port, protocol, motor_id, POSITION_P_GAIN, 2)
        print("Holding:", motor_id, JOINT_NAMES[motor_id],
              "at", goals[motor_id], "| P gain", gain, flush=True)

    return goals


def get_limits(port, protocol, goals):
    # How far each joint may be jogged this session: [lowest, highest].
    limits = {}
    for motor_id in ARM_JOINTS:
        lowest = goals[motor_id] - LOCAL_RANGE
        highest = goals[motor_id] + LOCAL_RANGE

        # Shoulder and wrist also have limits stored inside the motor.
        if motor_id == 12 or motor_id == 14:
            lowest = max(lowest, read_register(port, protocol, motor_id, MIN_POSITION_LIMIT, 4))
            highest = min(highest, read_register(port, protocol, motor_id, MAX_POSITION_LIMIT, 4))

        limits[motor_id] = [lowest, highest]
    return limits


# =====================================================================
#  Moving
# =====================================================================

def wait_until_stopped(port, protocol, motor_id):
    # Waits until the joint has stopped moving (not until the error is zero,
    # because gravity always leaves a small error). Returns "stopped",
    # "too much current" or "still moving".
    start_time = time.monotonic()
    last_position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
    still_readings = 0
    high_readings = 0

    while time.monotonic() - start_time < MOVE_TIMEOUT:
        time.sleep(0.1)

        current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
        if abs(current) > MAX_CURRENT:
            high_readings = high_readings + 1
        else:
            high_readings = 0
        if high_readings >= 3:             # three in a row, so one spike doesn't count
            return "too much current"

        position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
        if abs(position - last_position) <= 1:
            still_readings = still_readings + 1
        else:
            still_readings = 0
        last_position = position

        moving_time = time.monotonic() - start_time
        if still_readings >= 3 and moving_time > 0.8:
            return "stopped"

    return "still moving"


def move_joint(port, protocol, goals, limits, motor_id, new_goal):
    # Moves ONE joint. Returns True if the move worked.
    # If it didn't, the joint goes back to its old goal, and the arm keeps holding.
    if new_goal < limits[motor_id][0] or new_goal > limits[motor_id][1]:
        print("That is outside this session's range. Not moving.")
        return False

    old_goal = goals[motor_id]
    goals[motor_id] = new_goal             # remember it first, in case Ctrl+C lands here
    write_register(port, protocol, motor_id, GOAL_POSITION, 4, new_goal)
    result = wait_until_stopped(port, protocol, motor_id)

    position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
    current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
    error = position - new_goal
    print(motor_id, JOINT_NAMES[motor_id], old_goal, "->", new_goal,
          "| position", position, "| error", error, "| current", current, flush=True)

    if result != "too much current" and abs(error) <= MAX_POSITION_ERROR:
        return True

    print("Move did not work (" + result + "). Going back one step. The arm is still holding.")
    goals[motor_id] = old_goal
    write_register(port, protocol, motor_id, GOAL_POSITION, 4, old_goal)
    wait_until_stopped(port, protocol, motor_id)
    return False


# =====================================================================
#  Letting go: the ONLY part of this file that turns torque off
# =====================================================================

def turn_torque_off(port, protocol):
    # Turns off all five motors right away. The arm falls if nothing supports it.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    # Ignore more Ctrl+C presses from here, so a second press can't interrupt this job.
    reset_connection(port)

    everything_off = True
    for motor_id in ALL_MOTORS:
        # Try every motor, even if one of them doesn't answer.
        try:
            write_register(port, protocol, motor_id, TORQUE_ENABLE, 1, 0)
            if read_register(port, protocol, motor_id, TORQUE_ENABLE, 1) != 0:
                everything_off = False
        except (RuntimeError, SerialException, OSError) as problem:
            print(problem)
            everything_off = False

    if everything_off:
        print("Torque is off on all five motors.")
    else:
        print("NOT every motor confirmed torque off. UNPLUG THE 12 V NOW.")


def release_arm(port, protocol):
    # The normal way to finish.
    # Returns True if the arm was released, False if it is still holding.
    print()
    print("Torque is still ON. Turning it off will make the arm FALL.")
    print("Support the arm with one hand (fingers away from the joints).")
    answer = input("Type RELEASE to let go, or just press Enter to keep holding: ")

    if answer != "RELEASE":
        print("Torque left ON.")
        return False

    turn_torque_off(port, protocol)
    return True


# =====================================================================
#  Keyboard control
# =====================================================================

def print_help():
    print()
    print("1 base  2 shoulder  3 elbow  4 wrist   = choose a joint")
    print("+ or -  = move one small step      b = undo the last step")
    print("p = print readings   h = help      q = finish (asks before letting go)")
    print("Ctrl+C = EMERGENCY: torque off right away, the arm FALLS")
    print()


def keyboard_control(port, protocol, goals, limits):
    selected = 13
    history = []                           # every move we made, so b can undo it
    last_problems = []
    print_help()
    print("Elbow selected. Lift the gripper clear of the plate before using the base.")

    while True:
        problems = find_problems(port, protocol, goals)
        if problems != last_problems:
            for problem in problems:
                print("WARNING:", problem)
            if len(problems) == 0:
                print("Back to normal.")
            last_problems = problems

        if not msvcrt.kbhit():
            time.sleep(0.05)
            continue

        key = msvcrt.getwch().lower()

        if key in ["1", "2", "3", "4"]:
            selected = 10 + int(key)
            print("Selected", selected, JOINT_NAMES[selected])

        elif key in ["+", "=", "-"]:
            if len(problems) > 0:
                print("Not moving while there is a warning. Use b to go back, or q to finish.")
            else:
                old_goal = goals[selected]
                if key == "-":
                    new_goal = old_goal - STEP_COUNTS
                else:
                    new_goal = old_goal + STEP_COUNTS
                if move_joint(port, protocol, goals, limits, selected, new_goal):
                    history.append([selected, old_goal])

        elif key == "b":
            if len(history) == 0:
                print("Nothing to undo.")
            else:
                last_move = history[-1]
                if move_joint(port, protocol, goals, limits, last_move[0], last_move[1]):
                    history.pop()

        elif key == "p":
            print_readings(port, protocol, goals)

        elif key == "h":
            print_help()

        elif key == "\x03":                    # sometimes Ctrl+C arrives as a key
            raise KeyboardInterrupt

        elif key == "q":
            if release_arm(port, protocol):
                return

        # Throw away extra key presses, so holding a key doesn't queue many moves.
        # But never throw away a Ctrl+C.
        while msvcrt.kbhit():
            if msvcrt.getwch() == "\x03":
                raise KeyboardInterrupt


# =====================================================================
#  Main
# =====================================================================

def jog_arm():
    print("Before starting: base secured, gripper empty, soft support under the arm,")
    print("hands clear, and the 12 V plug within reach.")
    if input("Type JOG to start: ") != "JOG":
        return

    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)
    may_be_holding = False

    try:
        if not port.openPort() or not port.setBaudRate(BAUD_RATE):
            print("Could not open", PORT_NAME)
            return

        may_be_holding = True
        goals = start_holding(port, protocol)
        limits = get_limits(port, protocol, goals)
        keyboard_control(port, protocol, goals, limits)
        may_be_holding = False

    except (KeyboardInterrupt, EOFError):
        # EOFError: on Windows, Ctrl+C at a typing prompt can sometimes arrive this way.
        # You pressed Ctrl+C: let go immediately, without asking.
        print()
        print("EMERGENCY STOP")
        if may_be_holding:
            turn_torque_off(port, protocol)
            may_be_holding = False

    except (RuntimeError, SerialException, OSError) as problem:
        # We do NOT turn torque off here. That was the bug that dropped the arm.
        print()
        print("PROGRAM STOPPED:", problem)

    finally:
        port.closePort()
        if may_be_holding:
            print("The motors were NOT told to let go, so the arm may still be holding.")
            print("Either run this program again to take back control,")
            print("or support the arm by hand and then unplug the 12 V.")


if __name__ == "__main__":
    jog_arm()
