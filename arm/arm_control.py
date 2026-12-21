# ACTING: makes the robot's move happen in the real world.
# For now there's no arm, so it asks the human to color the square for the robot.
# LATER: this will send "PLACE 4" to the ESP32 over USB and wait for "DONE".


def place_our_piece(square, color_name):
    # square     = which square (0 to 8)
    # color_name = "BLUE" or "GREEN"
    print("Robot plays square", square + 1, "- please color it", color_name, "for the robot.")


# ---------- Self-test: only runs with "python arm/arm_control.py" ----------
if __name__ == "__main__":
    place_our_piece(4, "GREEN")