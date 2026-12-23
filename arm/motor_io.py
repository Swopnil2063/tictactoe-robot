# Low-level DYNAMIXEL communication and setup.
# Only temporary RAM registers are written; calibration and operating modes stay unchanged.
from dynamixel_sdk import COMM_SUCCESS
from serial import SerialException

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

ARM_JOINTS = [11, 12, 13, 14]
MOTOR_IDS = [11, 12, 13, 14, 15]
ALL_IDS = MOTOR_IDS
EXPECTED_MODES = [4, 3, 4, 3, 5]
EXPECTED_OFFSETS = [1999, 0, -1098, 0, 0]

TORQUE = 64
TORQUE_ENABLE = TORQUE
GOAL_PWM = 100
GOAL_CURRENT = 102
PROFILE_ACCELERATION = 108
PROFILE_VELOCITY = 112
GOAL_POSITION = 116
PRESENT_CURRENT = 126
PRESENT_POSITION = 132

# Temporary experimental limits; not safety-rated hardware limits.
PWM_LIMITS = {11: 88, 12: 354, 13: 354, 14: 354}
PROFILE = {PROFILE_ACCELERATION: 1, PROFILE_VELOCITY: 5}
LOCAL_RANGE = 340
START_TOLERANCE = 3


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

def write_register(port, protocol, motor_id, address, size, value):
    # Only these temporary RAM registers may be changed.
    if address not in [TORQUE_ENABLE, GOAL_PWM,
                       PROFILE_ACCELERATION, PROFILE_VELOCITY, GOAL_POSITION]:
        raise RuntimeError("Unexpected write address.")
    if motor_id not in MOTOR_IDS:
        raise RuntimeError("Unexpected motor ID.")
    if motor_id == 15 and (address != TORQUE_ENABLE or value != 0):
        raise RuntimeError("Gripper must remain torque OFF.")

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
        raise RuntimeError("Motor " + str(motor_id) + ", register " + str(address)
                           + ": requested " + str(value) + ", read " + str(actual_value))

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

        if motor_id in ARM_JOINTS:
            original_settings[motor_id] = []
            settings = [[GOAL_PWM, 2], [PROFILE_ACCELERATION, 4], [PROFILE_VELOCITY, 4]]
            for setting in settings:
                address = setting[0]
                size = setting[1]
                old_value = read_register(port, protocol, motor_id, address, size)
                if address == GOAL_PWM and not 0 < old_value <= 885:
                    raise RuntimeError("Unexpected original Goal PWM.")
                original_settings[motor_id].append([address, size, old_value])

    return original_settings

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

def restore_settings(port, protocol, original_settings):
    # Never restore larger PWM/profile limits while any joint is powered.
    for motor_id in MOTOR_IDS:
        if read_register(port, protocol, motor_id, TORQUE, 1) != 0:
            raise RuntimeError("Cannot restore settings until torque is OFF.")
    for motor_id in ARM_JOINTS:
        for setting in original_settings[motor_id]:
            write_register(port, protocol, motor_id, setting[0], setting[1], setting[2])
    print("Original PWM and profile settings restored.")


def supported_shutdown(port, protocol, original_settings):
    # Called ONLY after the operator explicitly confirms physical support.
    all_off = True
    for motor_id in MOTOR_IDS:
        try:
            write_register(port, protocol, motor_id, TORQUE, 1, 0)
        except (RuntimeError, SerialException, OSError) as error:
            print("Torque OFF failed for", motor_id, error)
            all_off = False
    if all_off == False:
        print("Torque OFF could not be verified. Cut the 12 V power with support in place.")
        return False
    print("Torque OFF verified on all motors.")
    try:
        restore_settings(port, protocol, original_settings)
    except (RuntimeError, SerialException, OSError) as error:
        print("Torque is OFF, but RAM settings restoration failed:", error)
    return True
