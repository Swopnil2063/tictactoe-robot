# Read-only test: get each motor's torque status and current encoder position.
# No torque commands, position commands, or configuration writes are sent.

from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0
MOTOR_IDS = [11, 12, 13, 14, 15]

# Addresses from the XM430-W350 control table.
TORQUE_ENABLE_ADDRESS = 64       # 1 byte: is torque enabled?
PRESENT_POSITION_ADDRESS = 132   # 4 bytes: current encoder position
COUNTS_PER_REVOLUTION = 4096


def read_motor_positions():
    serial_port = PortHandler(PORT_NAME)
    motor_protocol = PacketHandler(PROTOCOL_VERSION)

    if not serial_port.openPort():
        print("Could not open", PORT_NAME)
        return

    try:
        if not serial_port.setBaudRate(BAUD_RATE):
            print("Could not set the communication baud rate")
            return

        for motor_id in MOTOR_IDS:
            # Read the one-byte torque status. We do NOT change it.
            torque, result, error = motor_protocol.read1ByteTxRx(
                serial_port, motor_id, TORQUE_ENABLE_ADDRESS
            )

            if result != COMM_SUCCESS or error != 0:
                print(f"Motor {motor_id}: torque status read failed "
                      f"(communication result={result}, motor error={error})")
                continue

            # Read the four-byte current position from the encoder.
            position_counts, result, error = motor_protocol.read4ByteTxRx(
                serial_port, motor_id, PRESENT_POSITION_ADDRESS
            )

            if result != COMM_SUCCESS or error != 0:
                print(f"Motor {motor_id}: position read failed "
                      f"(communication result={result}, motor error={error})")
                continue

            # Interpret the returned unsigned number as a signed 32-bit position.
            # The register can contain negative counts, especially with torque off.
            if position_counts >= 2**31:
                position_counts -= 2**32

            # 4096 encoder counts correspond to a full 360-degree revolution.
            # This is the reported encoder angle, not a calibrated robot joint angle.
            encoder_degrees = position_counts * 360 / COUNTS_PER_REVOLUTION

            print(f"Motor {motor_id}: torque={torque}, "
                  f"position={position_counts} counts, "
                  f"encoder angle={encoder_degrees:.2f} degrees")

    finally:
        serial_port.closePort()


if __name__ == "__main__":
    read_motor_positions()
