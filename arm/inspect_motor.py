# Read-only inspection before attempting the first powered movement.
# This program does not write registers or enable torque.

from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

# Inspect just one motor first. Confirm ID 11 is physically the base joint.
MOTOR_ID = 11

# Each item contains: name, control table address, number of bytes.
# These addresses are from the XM430-W350 control table.
SETTINGS = [
    ("Drive mode", 10, 1),
    ("Operating mode", 11, 1),
    ("Homing offset (counts)", 20, 4),
    ("PWM limit", 36, 2),
    ("Current limit", 38, 2),
    ("Velocity limit", 44, 4),
    ("Maximum position (counts)", 48, 4),
    ("Minimum position (counts)", 52, 4),
    ("Torque enabled", 64, 1),
    ("Status return level", 68, 1),
    ("Hardware error status", 70, 1),
    ("Bus watchdog", 98, 1),
    ("Goal PWM", 100, 2),
    ("Profile acceleration", 108, 4),
    ("Profile velocity", 112, 4),
    ("Goal position (counts)", 116, 4),
    ("Present position (counts)", 132, 4),
    ("Input voltage (0.1 V units)", 144, 2),
    ("Temperature (C)", 146, 1),
]


def inspect_motor():
    serial_port = PortHandler(PORT_NAME)
    motor_protocol = PacketHandler(PROTOCOL_VERSION)

    if not serial_port.openPort():
        print("Could not open", PORT_NAME)
        return

    try:
        if not serial_port.setBaudRate(BAUD_RATE):
            print("Could not set the baud rate")
            return

        print(f"Reading existing settings of motor {MOTOR_ID}")
        for name, address, size in SETTINGS:

            # Select the SDK read function that matches the register size.
            if size == 1:
                value, result, error = motor_protocol.read1ByteTxRx(
                    serial_port, MOTOR_ID, address
                )
            elif size == 2:
                value, result, error = motor_protocol.read2ByteTxRx(
                    serial_port, MOTOR_ID, address
                )
            else:
                value, result, error = motor_protocol.read4ByteTxRx(
                    serial_port, MOTOR_ID, address
                )

            if result != COMM_SUCCESS:
                print(f"{name}: read failed ({motor_protocol.getTxRxResult(result)})")
                continue

            # These specific registers contain signed values.
            if address in (20, 116, 132) and value >= 2**31:
                value -= 2**32
            if address == 100 and value >= 2**15:
                value -= 2**16

            print(f"{name}: {value}")
            if error != 0:
                print("  Motor reported:", motor_protocol.getRxPacketError(error))

    finally:
        serial_port.closePort()


if __name__ == "__main__":
    inspect_motor()
