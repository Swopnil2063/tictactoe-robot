# This program only checks which DYNAMIXEL motors respond.
# It does NOT enable torque, move a motor, or write motor settings.

from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# Connection settings: check COM7 in Device Manager before running.
PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

# The expected motor IDs, based on the standard OpenMANIPULATOR-X.
MOTOR_IDS = [11, 12, 13, 14, 15]


def detect_motors():
    # The serial port is the communication channel to the OpenCR.
    serial_port = PortHandler(PORT_NAME)

    # This object creates and interprets DYNAMIXEL packets.
    motor_protocol = PacketHandler(PROTOCOL_VERSION)

    # openPort() returns True if the port opens successfully.
    if not serial_port.openPort():
        print("Could not open", PORT_NAME)
        return

    try:
        # Configure the communication speed, not the motor's speed.
        if not serial_port.setBaudRate(BAUD_RATE):
            print("Could not set the communication baud rate")
            return

        print("Connected to", PORT_NAME)
        print("Checking motor IDs:", MOTOR_IDS)

        for motor_id in MOTOR_IDS:
            # Ask this motor: "Are you there?"
            # ping() returns three values.
            model_number, communication_result, motor_error = motor_protocol.ping(
                serial_port, motor_id
            )

            if communication_result == COMM_SUCCESS:
                print(f"Motor {motor_id} responded. Model number: {model_number}")

                if motor_error != 0:
                    print("Motor reported:", motor_protocol.getRxPacketError(motor_error))
            else:
                # A failed ping does not necessarily mean the motor is broken.
                print(f"Motor {motor_id}: {motor_protocol.getTxRxResult(communication_result)}")

    finally:
        # Always release the serial port, including after an error.
        serial_port.closePort()


# Run the test only when this file is executed directly.
if __name__ == "__main__":
    detect_motors()
