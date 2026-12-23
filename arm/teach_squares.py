# PURPOSE: save where the arm must be to hover above each of the nine squares.
#
# How it works: torque is OFF, so the arm is limp. YOU hold the arm and move it
# by hand above a square. The program reads the four joint positions and saves them.
#
# This program only READS from the motors. It never moves the arm.
#
# Run from the project folder:  python arm/teach_squares.py
# Saved in:                     arm/square_positions.json

import json
import os
import time
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

ALL_MOTORS = [11, 12, 13, 14, 15]
ARM_JOINTS = [11, 12, 13, 14]      # base, shoulder, elbow, wrist
TORQUE_ENABLE = 64
PRESENT_POSITION = 132

SECONDS_TO_GET_READY = 5           # time to get both hands on the arm
SECONDS_TO_WAIT = 20               # give up if the arm never holds still
STILL_RANGE = 8                    # counts (0.7 degrees): moving less than this = "still"
READINGS_NEEDED = 10               # 10 readings, 0.1 second apart = 1 second of stillness

# Save the file next to this program, no matter which folder we run it from.
THIS_FOLDER = os.path.dirname(os.path.abspath(__file__))
SAVE_FILE = os.path.join(THIS_FOLDER, "square_positions.json")


def read_register(port, protocol, motor_id, address, size):
    # Reads one register. Tries 5 times, because one lost message is normal.
    for attempt in range(5):
        if size == 1:
            response = protocol.read1ByteTxRx(port, motor_id, address)
        else:
            response = protocol.read4ByteTxRx(port, motor_id, address)

        value = response[0]
        communication_result = response[1]

        if communication_result == COMM_SUCCESS:
            # A position can be negative, but arrives as a big positive number.
            if address == PRESENT_POSITION and value >= 2 ** 31:
                value = value - 2 ** 32
            return value
        time.sleep(0.02)

    raise RuntimeError("No answer from motor " + str(motor_id))


def torque_is_off(port, protocol):
    # The arm must be limp, or you would be fighting the motors.
    for motor_id in ALL_MOTORS:
        if read_register(port, protocol, motor_id, TORQUE_ENABLE, 1) != 0:
            print("Motor", motor_id, "still has torque ON.")
            return False
    return True


def read_arm_position(port, protocol):
    # Returns the four joint positions as a list: [base, shoulder, elbow, wrist]
    position = []
    for motor_id in ARM_JOINTS:
        position.append(read_register(port, protocol, motor_id, PRESENT_POSITION, 4))
    return position


def is_still(readings):
    # readings = the last few arm positions.
    # Still means: every joint's biggest and smallest reading are close together.
    for joint in range(4):
        values = []
        for reading in readings:
            values.append(reading[joint])
        if max(values) - min(values) > STILL_RANGE:
            return False
    return True


def wait_until_still(port, protocol):
    # Returns the arm position once you hold it still for a second.
    # Returns None if that doesn't happen in time.
    readings = []
    start_time = time.monotonic()

    while time.monotonic() - start_time < SECONDS_TO_WAIT:
        readings.append(read_arm_position(port, protocol))
        if len(readings) > READINGS_NEEDED:
            readings.pop(0)                # forget the oldest reading

        if len(readings) == READINGS_NEEDED and is_still(readings):
            return readings[-1]            # [-1] = the last item, the newest reading

        time.sleep(0.1)

    return None


def load_squares():
    # Loads squares saved earlier, so you can stop and continue another time.
    if not os.path.exists(SAVE_FILE):
        return {}
    with open(SAVE_FILE, "r") as file:
        return json.load(file)


def save_squares(squares):
    with open(SAVE_FILE, "w") as file:
        json.dump(squares, file, indent=4)


def show_squares(squares):
    print()
    print("Square: [base, shoulder, elbow, wrist]")
    for number in range(1, 10):
        name = str(number)
        if name in squares:
            print("  ", name, ":", squares[name])
        else:
            print("  ", name, ": not saved yet")
    print()


def teach_one_square(port, protocol, squares, name):
    if not torque_is_off(port, protocol):
        print("Turn torque off first: run jog_arm.py, press q, support the arm, type RELEASE.")
        return

    print("Hold the arm, with the gripper above the CENTER of square", name)
    for seconds_left in range(SECONDS_TO_GET_READY, 0, -1):
        print("  ", seconds_left)
        time.sleep(1)

    print("Now hold still...")
    position = wait_until_still(port, protocol)

    if position is None:
        print("The arm kept moving, so nothing was saved. Try this square again.")
        return

    # The base motor also counts full turns, so the same angle can read 1804 or 5900
    # (5900 - 4096 = 1804). Remove the extra turn, so all squares are easy to compare.
    while position[0] >= 4048:
        position[0] = position[0] - 4096
    while position[0] < -48:
        position[0] = position[0] + 4096

    squares[name] = position
    save_squares(squares)                  # save right away, so nothing is lost
    print("\aSAVED square", name, ":", position)      # \a makes a beep


def teach_squares():
    port = PortHandler(PORT_NAME)
    protocol = PacketHandler(PROTOCOL_VERSION)

    if not port.openPort() or not port.setBaudRate(BAUD_RATE):
        print("Could not open", PORT_NAME)
        return

    try:
        squares = load_squares()
        print("The arm must be LIMP (torque off). Support it with your hands.")
        show_squares(squares)

        while True:
            answer = input("Square to teach (1-9), s = show, q = quit: ").strip().lower()
            if answer == "q":
                break
            elif answer == "s":
                show_squares(squares)
            elif answer in ["1", "2", "3", "4", "5", "6", "7", "8", "9"]:
                teach_one_square(port, protocol, squares, answer)
            else:
                print("Type a number from 1 to 9, s or q.")

    except RuntimeError as problem:
        print("Stopped:", problem)
    except KeyboardInterrupt:
        print()
        print("Stopped. The squares you saved are safe.")
    finally:
        port.closePort()

    print("Rest the arm on its support before you let go.")


if __name__ == "__main__":
    teach_squares()
