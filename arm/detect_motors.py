# Read-only motor detection test for the OpenCR USB-to-DYNAMIXEL bridge.
# This script does NOT enable torque, move motors, or change motor settings.
# Run from the repository root: python arm/detect_motors.py

from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT = "COM7"          # Check Device Manager and change if necessary.
BAUD_RATE = 1000000    # Standard OpenMANIPULATOR-X bus: 1 Mbps.
PROTOCOL = 2.0        # DYNAMIXEL Protocol 2.0.


def detect_motors():
    # PortHandler manages the serial connection to the OpenCR.
    port = PortHandler(PORT)

    # PacketHandler builds and interprets DYNAMIXEL instruction packets.
    packet = PacketHandler(PROTOCOL)

    if not port.openPort():
        raise SystemExit("Could not open " + PORT)

    try:
        # Set the serial interface speed; this does not change motor settings.
        if not port.setBaudRate(BAUD_RATE):
            raise SystemExit("Could not set the baud rate")

        # range(11, 16) produces IDs 11, 12, 13, 14 and 15.
        # These are the expected IDs, not yet verified on our arm.
        for motor_id in range(11, 16):

            # A ping requests a response without commanding movement.
            model, result, error = packet.ping(port, motor_id)

            if result == COMM_SUCCESS:
                print(f"Motor {motor_id} responded. Model number: {model}")
                if error != 0:
                    print("  Motor reported:", packet.getRxPacketError(error))
            else:
                print(f"Motor {motor_id}: {packet.getTxRxResult(result)}")

    finally:
        # Release the COM port even if an error occurs.
        port.closePort()


if __name__ == "__main__":
    detect_motors()
