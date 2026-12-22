# PURPOSE:
# Identify motor 11 by changing its built-in LED for four seconds.
# No torque, position, speed or calibration registers are written.
# The original LED setting is restored at the end.

import time
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS


PORT_NAME = "COM7"
BAUD_RATE = 1000000
PROTOCOL_VERSION = 2.0

MOTOR_ID = 11
ARM_MOTOR_IDS = [11, 12, 13, 14, 15]

# Addresses from the XM430-W350 control table.
SECONDARY_ID_ADDRESS = 12
TORQUE_ADDRESS = 64
LED_ADDRESS = 65
HARDWARE_ERROR_ADDRESS = 70


# ---------- 1. Read a one-byte register ----------

def read_byte(serial_port, motor_protocol, motor_id, address):
    response = motor_protocol.read1ByteTxRx(
        serial_port, motor_id, address
    )

    value = response[0]
    communication_result = response[1]
    motor_error = response[2]

    # raise stops the function instead of returning an unreliable value.
    if communication_result != COMM_SUCCESS:
        message = motor_protocol.getTxRxResult(communication_result)
        raise RuntimeError("Read failed: " + message)

    if motor_error != 0:
        message = motor_protocol.getRxPacketError(motor_error)
        raise RuntimeError("Motor reported: " + message)

    return value


# ---------- 2. Write ONLY to the LED register ----------

def write_led(serial_port, motor_protocol, led_value):
    # This function always uses address 65, never a movement register.
    response = motor_protocol.write1ByteTxRx(
        serial_port, MOTOR_ID, LED_ADDRESS, led_value
    )

    # A WRITE returns two values, not three like a READ.
    communication_result = response[0]
    motor_error = response[1]

    if communication_result != COMM_SUCCESS:
        message = motor_protocol.getTxRxResult(communication_result)
        raise RuntimeError("LED write failed: " + message)

    if motor_error != 0:
        message = motor_protocol.getRxPacketError(motor_error)
        raise RuntimeError("Motor reported: " + message)


# ---------- 3. Run the LED test ----------

def test_motor_led():
    serial_port = PortHandler(PORT_NAME)
    motor_protocol = PacketHandler(PROTOCOL_VERSION)

    port_opened = serial_port.openPort()

    if port_opened == False:
        print("Could not open", PORT_NAME)
        return

    try:
        baud_rate_set = serial_port.setBaudRate(BAUD_RATE)

        if baud_rate_set == False:
            print("Could not set the baud rate")
            return

        # Check all five motors. We do NOT disable or enable torque.
        # Stop without writing anything if torque is already enabled.
        for motor_id in ARM_MOTOR_IDS:
            torque = read_byte(
                serial_port, motor_protocol, motor_id, TORQUE_ADDRESS
            )

            print("Motor", motor_id, "torque:", torque)

            if torque != 0:
                print("Test cancelled: a motor has torque enabled.")
                return

            # A secondary ID can cause another motor to receive the write.
            # Make sure no other known arm motor shares our target ID.
            if motor_id != MOTOR_ID:
                secondary_id = read_byte(
                    serial_port, motor_protocol, motor_id, SECONDARY_ID_ADDRESS
                )

                if secondary_id == MOTOR_ID:
                    print("Test cancelled: another motor shares this ID.")
                    return

        hardware_error = read_byte(
            serial_port, motor_protocol, MOTOR_ID, HARDWARE_ERROR_ADDRESS
        )

        if hardware_error != 0:
            print("Test cancelled: motor", MOTOR_ID, "reports a hardware error.")
            return

        # Remember the existing LED setting before modifying it.
        original_led = read_byte(
            serial_port, motor_protocol, MOTOR_ID, LED_ADDRESS
        )

        if original_led == 0:
            test_led = 1
        elif original_led == 1:
            test_led = 0
        else:
            print("Test cancelled: unexpected LED value.")
            return

        print("Watch the LED on motor", MOTOR_ID, "from a safe distance.")
        print("Original LED value:", original_led)

        # finally restores the LED even if the test is interrupted.
        # Restoration is attempted even if the first write times out,
        # because the motor might have received it without replying.
        try:
            write_led(serial_port, motor_protocol, test_led)

            # Read the register again to verify the write.
            current_led = read_byte(
                serial_port, motor_protocol, MOTOR_ID, LED_ADDRESS
            )

            if current_led != test_led:
                raise RuntimeError("LED readback did not match the command.")

            print("Temporary LED value:", current_led)
            time.sleep(4)

        finally:
            write_led(serial_port, motor_protocol, original_led)

            restored_led = read_byte(
                serial_port, motor_protocol, MOTOR_ID, LED_ADDRESS
            )

            if restored_led != original_led:
                raise RuntimeError("Could not verify original LED setting.")

            print("Restored LED value:", restored_led)

        print("LED test complete. No movement registers were written.")

    except RuntimeError as error:
        print("Test stopped:", error)
        print("If an LED write failed, its original state may not be restored.")

    finally:
        serial_port.closePort()


if __name__ == "__main__":
    test_motor_led()
