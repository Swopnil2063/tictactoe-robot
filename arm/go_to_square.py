# PURPOSE: type a square number, and the arm moves above that square by itself.
#
# It uses the positions you taught in teach_squares.py.
# It only visits the HOVER positions (about 4 cm up). It never goes down to the plate,
# and it doesn't use the gripper yet.
#
# Same safety rule as jog_arm.py: torque off = the arm FALLS.
#   q       = normal finish. Asks you to support the arm and type RELEASE.
#   Ctrl+C  = EMERGENCY. Torque off right away. The arm falls.
#
# Run from the project folder:  python arm/go_to_square.py

import json
import os
import time
from serial import SerialException
from dynamixel_sdk import PortHandler, PacketHandler

# Reuse the functions that already work in jog_arm.py.
from jog_arm import (
    PORT_NAME, BAUD_RATE, PROTOCOL_VERSION, ARM_JOINTS, JOINT_NAMES,
    GOAL_POSITION, PRESENT_CURRENT, PRESENT_POSITION,
    PROFILE_VELOCITY, PROFILE_ACCELERATION, MAX_CURRENT,
    read_register, write_register, read_positions, find_problems,
    start_holding, release_arm, turn_torque_off,
)

THIS_FOLDER = os.path.dirname(os.path.abspath(__file__))
SAVE_FILE = os.path.join(THIS_FOLDER, "square_positions.json")

FULL_TURN = 4096                   # counts in one full turn
MAX_START_DISTANCE = 200           # counts (about 18 degrees): must start this close to a square
MAX_BASE_MOVE = 1200               # counts (about 105 degrees): more than any real move needs
COUNTS_PER_STEP = 5                # how far the goal moves each time around the loop (speed)
STEP_PAUSE = 0.03                  # seconds between those tiny goal changes
MAX_LAG = 120                      # counts: further behind than this = something is blocking it
MAX_CORRECTION = 60                # counts (about 5 degrees): most we will ever aim higher/lower
CORRECTION_ROUNDS = 4              # how many times to look and adjust after arriving
CLOSE_ENOUGH = 3                   # counts (about 0.3 degrees)
MOTOR_VELOCITY = 25                # the motor's own speed limit, about 5.7 RPM
MOTOR_ACCELERATION = 5


# =====================================================================
#  The saved squares
# =====================================================================

def load_squares():
    # Returns, for example: {"5": {11: 1974, 12: 1999, 13: 2162, 14: 2951}, ...}
    if not os.path.exists(SAVE_FILE):
        return {}
    with open(SAVE_FILE, "r") as file:
        saved = json.load(file)

    squares = {}
    for name in saved:
        numbers = saved[name]
        squares[name] = {11: numbers[0], 12: numbers[1], 13: numbers[2], 14: numbers[3]}
    return squares


def fix_base_turns(saved_base, base_now):
    # The base motor also counts full turns, and that count can change after the
    # 12 V is unplugged. So the SAME angle can read 1804 one day and 5900 the next
    # (5900 - 4096 = 1804).
    # This picks the version closest to where the base is now,
    # so the arm never spins a whole turn to get somewhere it nearly is.
    target = saved_base
    while target - base_now > FULL_TURN / 2:
        target = target - FULL_TURN
    while target - base_now < -FULL_TURN / 2:
        target = target + FULL_TURN
    return target


def get_target(squares, name, positions_now):
    target = dict(squares[name])           # a copy, so the saved numbers don't change
    target[11] = fix_base_turns(target[11], positions_now[11])
    return target


def find_nearest_square(squares, positions_now):
    # Which saved square is the arm closest to? Returns its name and the distance,
    # where distance = the joint that is furthest off.
    nearest_name = None
    nearest_distance = None
    for name in squares:
        target = get_target(squares, name, positions_now)
        distance = 0
        for motor_id in ARM_JOINTS:
            distance = max(distance, abs(target[motor_id] - positions_now[motor_id]))
        if nearest_distance is None or distance < nearest_distance:
            nearest_name = name
            nearest_distance = distance
    return nearest_name, nearest_distance


# =====================================================================
#  Moving
# =====================================================================

def hold_here(port, protocol, goals):
    # Stop pushing toward the target: each joint's goal becomes where it is now.
    positions = read_positions(port, protocol)
    for motor_id in ARM_JOINTS:
        goals[motor_id] = positions[motor_id]
        write_register(port, protocol, motor_id, GOAL_POSITION, 4, goals[motor_id])


def move_to(port, protocol, goals, target):
    # Moves all four joints together, so they start and finish at the same time.
    # Returns True if the arm got there.
    start = dict(goals)

    if abs(target[11] - start[11]) > MAX_BASE_MOVE:
        print("The base would have to turn too far. Not moving.")
        return False

    # The joint with the longest trip decides how many tiny steps we need.
    longest = 0
    for motor_id in ARM_JOINTS:
        longest = max(longest, abs(target[motor_id] - start[motor_id]))
    number_of_steps = int(longest / COUNTS_PER_STEP) + 1

    problem_readings = 0
    for step in range(1, number_of_steps + 1):
        fraction = step / number_of_steps          # goes from almost 0 up to 1
        reason = ""

        for motor_id in ARM_JOINTS:
            distance = target[motor_id] - start[motor_id]
            goals[motor_id] = start[motor_id] + round(distance * fraction)
            write_register(port, protocol, motor_id, GOAL_POSITION, 4, goals[motor_id])
            # Example: start 2000, target 2400. Halfway (fraction 0.5) the goal is 2200.

        for motor_id in ARM_JOINTS:
            position = read_register(port, protocol, motor_id, PRESENT_POSITION, 4)
            current = read_register(port, protocol, motor_id, PRESENT_CURRENT, 2)
            if abs(position - goals[motor_id]) > MAX_LAG:
                reason = JOINT_NAMES[motor_id] + " is stuck or too far behind"
            if abs(current) > MAX_CURRENT:
                reason = JOINT_NAMES[motor_id] + " is using too much current"

        if reason != "":
            problem_readings = problem_readings + 1
        else:
            problem_readings = 0
        if problem_readings >= 3:                  # three in a row, so one odd reading is fine
            print("STOPPED:", reason + ". Holding here.")
            hold_here(port, protocol, goals)
            return False

        time.sleep(STEP_PAUSE)

    time.sleep(0.7)                                # let the arm settle
    return True


def correct_sag(port, protocol, goals, target):
    # Gravity makes each joint stop a little below its goal.
    # The fix is like throwing a ball at a target: if you keep landing low, aim higher.
    #
    # target = where we really want the joint (the saved position)
    # goals  = what we TELL the motor
    # Example: target 2000, but the joint stops at 2013 (13 too low).
    #          Tell the motor 1987 instead, and it stops at about 2000.
    for round_number in range(CORRECTION_ROUNDS):
        positions = read_positions(port, protocol)
        changed = False

        for motor_id in ARM_JOINTS:
            miss = target[motor_id] - positions[motor_id]
            if abs(miss) > CLOSE_ENOUGH:
                new_goal = goals[motor_id] + miss

                # Never aim more than MAX_CORRECTION away from the real target.
                new_goal = max(new_goal, target[motor_id] - MAX_CORRECTION)
                new_goal = min(new_goal, target[motor_id] + MAX_CORRECTION)

                goals[motor_id] = new_goal
                write_register(port, protocol, motor_id, GOAL_POSITION, 4, new_goal)
                changed = True

        if not changed:
            return
        time.sleep(0.5)                            # let the arm move and settle


def print_result(port, protocol, goals, target, positions_before):
    # Shows how far each joint was from the saved position, before and after correcting.
    positions = read_positions(port, protocol)
    for motor_id in ARM_JOINTS:
        print("  ", JOINT_NAMES[motor_id],
              "| off by", positions_before[motor_id] - target[motor_id],
              "-> now", positions[motor_id] - target[motor_id],
              "| aimed", goals[motor_id] - target[motor_id], "to fix it")


# =====================================================================
#  Main
# =====================================================================

def control_loop(port, protocol, squares, goals):
    while True:
        problems = find_problems(port, protocol, goals)
        for problem in problems:
            print("WARNING:", problem)

        print()
        answer = input("Go to square (1-9), or q to finish: ").strip().lower()

        if answer == "q":
            if release_arm(port, protocol):
                return
        elif answer not in squares:
            print("That square isn't saved. Type a saved square number, or q.")
        elif len(find_problems(port, protocol, goals)) > 0:
            print("Not moving while there is a problem. Support the arm and press q.")
        else:
            target = get_target(squares, answer, goals)
            print("Moving to square", answer, "...")
            if move_to(port, protocol, goals, target):
                print("Arrived above square", answer)
                positions_before = read_positions(port, protocol)
                correct_sag(port, protocol, goals, target)
                print_result(port, protocol, goals, target, positions_before)


def go_to_square():
    squares = load_squares()
    if len(squares) == 0:
        print("No saved squares. Run teach_squares.py first.")
        return

    print("Saved squares:", sorted(squares))
    print("Base secured, gripper empty, nothing on the board, 12 V plug within reach.")
    print("Hold the arm by hand above square 5, about where you taught it.")
    if input("Keep holding it, and type GO: ").strip().upper() != "GO":
        return

    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)
    may_be_holding = False

    try:
        if not port.openPort() or not port.setBaudRate(BAUD_RATE):
            print("Could not open", PORT_NAME)
            return

        # Start only if the arm is already near a saved square,
        # so its first move can't drag it across the plate.
        nearest = find_nearest_square(squares, read_positions(port, protocol))
        if nearest[1] > MAX_START_DISTANCE:
            print("The arm isn't close to any saved square (nearest is", nearest[0],
                  "and one joint is", nearest[1], "counts off).")
            print("Move it above a square by hand and run this again.")
            return

        may_be_holding = True
        goals = start_holding(port, protocol)
        for motor_id in ARM_JOINTS:
            write_register(port, protocol, motor_id, PROFILE_ACCELERATION, 4, MOTOR_ACCELERATION)
            write_register(port, protocol, motor_id, PROFILE_VELOCITY, 4, MOTOR_VELOCITY)

        print("The arm is holding itself near square", nearest[0] + ".")
        print("Let go slowly and move your hands away.")
        control_loop(port, protocol, squares, goals)
        may_be_holding = False

    except (KeyboardInterrupt, EOFError):
        # EOFError: on Windows, Ctrl+C at a typing prompt can sometimes arrive this way.
        print()
        print("EMERGENCY STOP")
        if may_be_holding:
            turn_torque_off(port, protocol)
            may_be_holding = False

    except (RuntimeError, SerialException, OSError) as problem:
        print()
        print("PROGRAM STOPPED:", problem)

    finally:
        port.closePort()
        if may_be_holding:
            print("The motors were NOT told to let go, so the arm may still be holding.")
            print("Support the arm by hand and then unplug the 12 V.")


if __name__ == "__main__":
    go_to_square()
