# PURPOSE:
# Read the existing settings of motor 11, or all five motors with --all.
# This helps us understand how it is configured before attempting movement.
# This program does NOT write to motor registers or enable torque.

import sys
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS


# ---------- 1. Communication settings ----------

PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

# The default is still motor 11. Use --all to inspect the entire arm.
MOTOR_ID = 11
ARM_MOTOR_IDS = [11, 12, 13, 14, 15]


# ---------- 2. Information we want to read ----------

# ROBOTIS defines a control table inside each motor.
# Every setting has a specific address and occupies a specific number of bytes.
#
# Each small list below contains three items:
# index 0 = the name we want to print
# index 1 = the register address
# index 2 = the number of bytes to read
#
# Example: ["Torque enabled", 64, 1]
# means read ONE BYTE from address 64 and label it as torque status.
#
# Creating this list does not communicate with the motor.

SETTINGS = [
    ["Firmware version", 6, 1],
    ["Drive mode", 10, 1],
    ["Operating mode", 11, 1],
    ["Secondary ID", 12, 1],
    ["Homing offset (counts)", 20, 4],
    ["PWM limit", 36, 2],
    ["Current limit", 38, 2],
    ["Velocity limit", 44, 4],
    ["Maximum position (counts)", 48, 4],
    ["Minimum position (counts)", 52, 4],
    ["Startup configuration", 60, 1],
    ["Shutdown configuration", 63, 1],
    ["Torque enabled", 64, 1],
    ["Status return level", 68, 1],
    ["Hardware error status", 70, 1],
    ["Bus watchdog", 98, 1],
    ["Goal PWM", 100, 2],
    ["Goal current (raw units)", 102, 2],
    ["Profile acceleration", 108, 4],
    ["Profile velocity", 112, 4],
    ["Goal position (counts)", 116, 4],
    ["Present current (raw units)", 126, 2],
    ["Present velocity (raw units)", 128, 4],
    ["Present position (counts)", 132, 4],
    ["Input voltage (0.1 V units)", 144, 2],
    ["Temperature (C)", 146, 1],
]


def inspect_motor(motor_ids=None):

    # If no motor list is provided, inspect only motor 11 as before.
    if motor_ids is None:
        motor_ids = [MOTOR_ID]

    # ---------- 3. Prepare the connection ----------

    # PortHandler manages the computer's serial connection to OpenCR.
    serial_port = PortHandler(PORT_NAME)

    # PacketHandler creates and interprets DYNAMIXEL messages.
    motor_protocol = PacketHandler(PROTOCOL_VERSION)

    # Try opening the serial port and save the returned True/False value.
    port_opened = serial_port.openPort()

    if port_opened == False:
        print("Could not open", PORT_NAME)
        return

    # try/finally makes sure the serial port is closed when we finish,
    # even if a later instruction fails.
    try:

        # Configure the communication speed, not the motor's rotation speed.
        baud_rate_set = serial_port.setBaudRate(BAUD_RATE)

        if baud_rate_set == False:
            print("Could not set the baud rate")
            return

        # Keep the port open while reading each requested motor.
        for motor_id in motor_ids:
            print("\nReading existing settings of motor", motor_id)


            # ---------- 4. Read one setting at a time ----------

            # Each iteration takes a small list from SETTINGS.
            # For example, setting could be ["Torque enabled", 64, 1].

            for setting in SETTINGS:

                # Extract the three pieces of information individually.
                register_name = setting[0]
                register_address = setting[1]
                number_of_bytes = setting[2]

                # We use a different SDK function depending on how many
                # bytes the register contains.
                # The function sends a request and receives a response.

                if number_of_bytes == 1:
                    response = motor_protocol.read1ByteTxRx(
                        serial_port, motor_id, register_address
                    )

                elif number_of_bytes == 2:
                    response = motor_protocol.read2ByteTxRx(
                        serial_port, motor_id, register_address
                    )

                else:
                    response = motor_protocol.read4ByteTxRx(
                        serial_port, motor_id, register_address
                    )

                # The SDK returns three values grouped together.
                # Extract each one separately instead of using tuple unpacking.
                value = response[0]
                communication_result = response[1]
                motor_error = response[2]


                # ---------- 5. Check whether communication worked ----------

                # Do not trust or print the register value if the read failed.
                # continue skips the remaining code for this iteration
                # and moves to the next setting in the list.

                if communication_result != COMM_SUCCESS:
                    error_message = motor_protocol.getTxRxResult(
                        communication_result
                    )
                    print(register_name + ": read failed -", error_message)
                    continue


                # ---------- 6. Interpret signed values ----------

                # Some four-byte registers can contain negative numbers.
                # The SDK returns the bits as an unsigned integer.
                # A signed 32-bit number with its top bit set is negative.
                # Subtracting 2**32 converts it to the correct signed value.
                # This only changes our Python variable, not the motor's memory.

                if register_address == 20 or register_address == 116 or register_address == 128 or register_address == 132:

                    if value >= 2 ** 31:
                        value = value - 2 ** 32

                # Goal PWM and the current readings are signed TWO-byte values.
                # Apply the same idea using 16 bits instead of 32 bits.

                if register_address == 100 or register_address == 102 or register_address == 126:

                    if value >= 2 ** 15:
                        value = value - 2 ** 16


                # ---------- 7. Display the response ----------

                print(register_name + ":", value)

                # Communication can succeed even when the motor reports an error.
                # Translate any motor error into a message we can read.
                if motor_error != 0:
                    motor_error_message = motor_protocol.getRxPacketError(
                        motor_error
                    )
                    print("Motor reported:", motor_error_message)

    finally:

        # Release COM7 so we or another program can use it again.
        serial_port.closePort()


# Run the function when this Python file is executed directly.
if __name__ == "__main__":
    # sys.argv contains the arguments written after the Python filename.
    # No argument means inspect motor 11. --all selects all five motors.
    if len(sys.argv) == 1:
        inspect_motor()
    elif len(sys.argv) == 2 and sys.argv[1] == "--all":
        inspect_motor(ARM_MOTOR_IDS)
    else:
        print("Usage: python arm/inspect_motor.py [--all]")
