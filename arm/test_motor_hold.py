# PURPOSE: Briefly enable torque on motor 11 at its current position.
# Optional --move commands a single +20 count displacement after enabling.
# Other motors stay torque OFF.
# Keep the arm supported even if power is lost. Keep hands clear.
# The temporary RAM limits are restored only after torque OFF is verified.

import time
import sys
from serial import SerialException
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0
MOTOR_ID = 11
ARM_MOTOR_IDS = [11, 12, 13, 14, 15]

TORQUE = 64
GOAL_PWM = 100
PROFILE_ACCELERATION = 108
PROFILE_VELOCITY = 112
GOAL_POSITION = 116
PRESENT_CURRENT = 126
PRESENT_POSITION = 132

# Conservative experimental settings (not certified safety limits).
# PWM 88 is about 10% output duty, not 10% of maximum torque.
# Profile velocity 5 is about 1.15 RPM.
TEST_PWM = 88
TEST_ACCELERATION = 1
TEST_VELOCITY = 5
HOLD_SECONDS = 2
MOVE_SECONDS = 3
MOVE_COUNTS = 20
MOVE_TOLERANCE = 3
MAX_POSITION_CHANGE = 20
MAX_CURRENT_READING = 200


def check_response(communication_result, motor_error, motor_protocol):
    if communication_result != COMM_SUCCESS:
        message = motor_protocol.getTxRxResult(communication_result)
        raise RuntimeError(message)

    if motor_error != 0:
        message = motor_protocol.getRxPacketError(motor_error)
        raise RuntimeError(message)


def read_register(serial_port, motor_protocol, motor_id, address, size):
    if size == 1:
        response = motor_protocol.read1ByteTxRx(serial_port, motor_id, address)
    elif size == 2:
        response = motor_protocol.read2ByteTxRx(serial_port, motor_id, address)
    else:
        response = motor_protocol.read4ByteTxRx(serial_port, motor_id, address)

    value = response[0]
    communication_result = response[1]
    motor_error = response[2]

    check_response(communication_result, motor_error, motor_protocol)

    # Position and current can be signed values.
    if address == GOAL_POSITION or address == PRESENT_POSITION:
        if value >= 2 ** 31:
            value = value - 2 ** 32

    if address == PRESENT_CURRENT or address == GOAL_PWM:
        if value >= 2 ** 15:
            value = value - 2 ** 16

    return value


def write_and_verify(serial_port, motor_protocol, address, size, value):
    # This test writes to motor 11 only, and only these RAM registers.
    if address not in [TORQUE, GOAL_PWM, PROFILE_ACCELERATION,
                       PROFILE_VELOCITY, GOAL_POSITION]:
        raise RuntimeError("Unexpected write address.")

    if size == 1:
        response = motor_protocol.write1ByteTxRx(
            serial_port, MOTOR_ID, address, value
        )
    elif size == 2:
        response = motor_protocol.write2ByteTxRx(
            serial_port, MOTOR_ID, address, value
        )
    else:
        # Encode negative counts as unsigned 32-bit bits for the SDK.
        raw_value = value
        if raw_value < 0:
            raw_value = raw_value + 2 ** 32
        response = motor_protocol.write4ByteTxRx(
            serial_port, MOTOR_ID, address, raw_value
        )

    communication_result = response[0]
    motor_error = response[1]
    check_response(communication_result, motor_error, motor_protocol)

    actual_value = read_register(
        serial_port, motor_protocol, MOTOR_ID, address, size
    )
    if actual_value != value:
        raise RuntimeError("Write verification failed at address " + str(address))


def test_motor_hold(move=False):
    # Default behavior is unchanged; --move is an explicit separate test.
    if move:
        print("Small movement test: base motor 11 only, +20 counts (about 1.76 degrees).")
        print("The support must allow this movement without dragging, catching or tipping.")
        required_confirmation = "MOVE"
    else:
        print("Stationary hold test: base motor 11 only, for about 2 seconds.")
        required_confirmation = "HOLD"

    print("Keep the arm independently supported, base secured, clearance clear.")
    print("Keep hands away and be ready to cut the 12 V supply if needed.")
    confirmation = input("Type " + required_confirmation + " to start, or press Enter to cancel: ")
    if confirmation != required_confirmation:
        print("Cancelled. No registers written.")
        return

    serial_port = PortHandler(PORT_NAME)
    motor_protocol = PacketHandler(PROTOCOL_VERSION)
    port_opened = False

    try:
        port_opened = serial_port.openPort()
        if port_opened == False:
            raise RuntimeError("Could not open COM port.")
        if serial_port.setBaudRate(BAUD_RATE) == False:
            raise RuntimeError("Could not set baud rate.")

        # ---------- 1. Check the observed configuration ----------
        for motor_id in ARM_MOTOR_IDS:
            torque = read_register(serial_port, motor_protocol, motor_id, TORQUE, 1)
            if torque != 0:
                raise RuntimeError("A motor already has torque enabled.")
            if motor_id != MOTOR_ID:
                secondary_id = read_register(serial_port, motor_protocol, motor_id, 12, 1)
                if secondary_id == MOTOR_ID:
                    raise RuntimeError("Another motor shares the target ID.")

        model = read_register(serial_port, motor_protocol, MOTOR_ID, 0, 2)
        drive_mode = read_register(serial_port, motor_protocol, MOTOR_ID, 10, 1)
        operating_mode = read_register(serial_port, motor_protocol, MOTOR_ID, 11, 1)
        hardware_error = read_register(serial_port, motor_protocol, MOTOR_ID, 70, 1)
        watchdog = read_register(serial_port, motor_protocol, MOTOR_ID, 98, 1)
        if model != 1020 or drive_mode != 0 or operating_mode != 4:
            raise RuntimeError("Base motor configuration differs from our inspection.")
        if hardware_error != 0 or watchdog != 0:
            raise RuntimeError("Unexpected hardware error or watchdog setting.")

        # ---------- 2. Save temporary settings ----------
        original_pwm = read_register(serial_port, motor_protocol, MOTOR_ID, GOAL_PWM, 2)
        original_acceleration = read_register(
            serial_port, motor_protocol, MOTOR_ID, PROFILE_ACCELERATION, 4
        )
        original_velocity = read_register(
            serial_port, motor_protocol, MOTOR_ID, PROFILE_VELOCITY, 4
        )
        if original_pwm <= 0 or original_pwm > 885:
            raise RuntimeError("Unexpected original Goal PWM.")

        # Never increase an existing finite restriction.
        pwm = min(original_pwm, TEST_PWM)
        acceleration = TEST_ACCELERATION
        velocity = TEST_VELOCITY
        if original_acceleration != 0:
            acceleration = min(original_acceleration, TEST_ACCELERATION)
        if original_velocity != 0:
            velocity = min(original_velocity, TEST_VELOCITY)

        try:
            # ---------- 3. Apply temporary RAM limits and match the goal ----------
            write_and_verify(serial_port, motor_protocol, GOAL_PWM, 2, pwm)
            write_and_verify(
                serial_port, motor_protocol, PROFILE_ACCELERATION, 4, acceleration
            )
            write_and_verify(serial_port, motor_protocol, PROFILE_VELOCITY, 4, velocity)

            start_position = read_register(
                serial_port, motor_protocol, MOTOR_ID, PRESENT_POSITION, 4
            )
            write_and_verify(
                serial_port, motor_protocol, GOAL_POSITION, 4, start_position
            )
            fresh_position = read_register(
                serial_port, motor_protocol, MOTOR_ID, PRESENT_POSITION, 4
            )
            if fresh_position != start_position:
                raise RuntimeError("Position changed during setup. Test cancelled.")
            if read_register(serial_port, motor_protocol, MOTOR_ID, TORQUE, 1) != 0:
                raise RuntimeError("Unexpected torque state before test.")

            # ---------- 4. Enable torque and observe ----------
            print("Start and goal position:", start_position)
            print("Temporary Goal PWM:", pwm)
            # Start by holding the current position, not the new target.
            target_position = start_position
            allowed_change = MAX_POSITION_CHANGE
            test_seconds = HOLD_SECONDS

            if move:
                target_position = start_position + MOVE_COUNTS
                allowed_change = MOVE_COUNTS + 10
                test_seconds = MOVE_SECONDS
                if target_position < -1048575 or target_position > 1048575:
                    raise RuntimeError("Target lies outside extended position range.")

            end_time = time.monotonic() + test_seconds
            write_and_verify(serial_port, motor_protocol, TORQUE, 1, 1)

            if move:
                held_position = read_register(
                    serial_port, motor_protocol, MOTOR_ID, PRESENT_POSITION, 4
                )
                if abs(held_position - start_position) > MOVE_TOLERANCE:
                    raise RuntimeError("Base did not settle at its starting position.")

                # Only now send a NEW goal to command the small rotation.
                print("New goal position:", target_position)
                write_and_verify(
                    serial_port, motor_protocol, GOAL_POSITION, 4, target_position
                )

            samples = 0
            settled_samples = 0
            while time.monotonic() < end_time:
                position = read_register(
                    serial_port, motor_protocol, MOTOR_ID, PRESENT_POSITION, 4
                )
                current = read_register(
                    serial_port, motor_protocol, MOTOR_ID, PRESENT_CURRENT, 2
                )
                hardware_error = read_register(
                    serial_port, motor_protocol, MOTOR_ID, 70, 1
                )
                print("Position:", position, "Current (raw):", current)

                samples = samples + 1
                if abs(position - start_position) > allowed_change:
                    raise RuntimeError("Position changed beyond the test threshold.")
                if abs(current) > MAX_CURRENT_READING or hardware_error != 0:
                    raise RuntimeError("Current or hardware error threshold reached.")
                if read_register(serial_port, motor_protocol, MOTOR_ID, TORQUE, 1) != 1:
                    raise RuntimeError("Torque is no longer enabled.")
                if move:
                    if position < start_position - MOVE_TOLERANCE:
                        raise RuntimeError("Unexpected movement away from the goal.")
                    if abs(target_position - position) <= MOVE_TOLERANCE:
                        settled_samples = settled_samples + 1
                    else:
                        settled_samples = 0
                    # Require three consecutive readings close to the goal.
                    if settled_samples >= 3:
                        print("Target reached within 3 encoder counts.")
                        break
                time.sleep(0.1)

            if samples == 0:
                raise RuntimeError("No monitoring samples were collected.")
            if move and settled_samples < 3:
                raise RuntimeError("Target not reached within the test duration. Do not increase PWM automatically.")

        finally:
            # ---------- 5. Disable torque before restoring any settings ----------
            # Even if an enable write timed out, it might have reached the motor.
            print("Disabling torque; cut 12 V if torque OFF cannot be confirmed.")
            try:
                write_and_verify(serial_port, motor_protocol, TORQUE, 1, 0)
            except (RuntimeError, SerialException) as error:
                print("CUT 12 V NOW: torque OFF could not be verified.")
                raise RuntimeError("Torque-off verification failed: " + str(error))
            print("Torque OFF verified.")

            write_and_verify(
                serial_port, motor_protocol, PROFILE_ACCELERATION, 4, original_acceleration
            )
            write_and_verify(
                serial_port, motor_protocol, PROFILE_VELOCITY, 4, original_velocity
            )
            write_and_verify(serial_port, motor_protocol, GOAL_PWM, 2, original_pwm)
            print("Original PWM and profile settings restored.")
            # Leave the last commanded goal in place with torque disabled.
            # Future tests must read the current position again before enabling torque.

        if move:
            print("Small movement test complete.")
        else:
            print("Stationary holding test complete.")

    except (RuntimeError, SerialException) as error:
        print("Test stopped:", error)
        print("If cleanup failed, cut power and re-inspect before another test.")
    except KeyboardInterrupt:
        print("Test interrupted. If torque OFF was not verified, cut power.")
    finally:
        if port_opened:
            serial_port.closePort()


if __name__ == "__main__":
    if len(sys.argv) == 1:
        test_motor_hold()
    elif len(sys.argv) == 2 and sys.argv[1] == "--move":
        test_motor_hold(move=True)
    else:
        print("Usage: python arm/test_motor_hold.py [--move]")
