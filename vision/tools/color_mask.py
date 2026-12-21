import cv2

camera = cv2.VideoCapture(0)


def do_nothing(new_value):
    pass
# OpenCV requires a function for every slider, to run when the slider moves.
# We don't need it to do anything, so this function does nothing.
# ("pass" means "do nothing". A function can't be completely empty.)


cv2.namedWindow("Sliders")
# Open an empty window called "Sliders".

cv2.createTrackbar("Hue low",     "Sliders", 100, 179, do_nothing)
cv2.createTrackbar("Hue high",    "Sliders", 130, 179, do_nothing)
cv2.createTrackbar("Sat low",     "Sliders", 100, 255, do_nothing)
cv2.createTrackbar("Sat high",    "Sliders", 255, 255, do_nothing)
cv2.createTrackbar("Bright low",  "Sliders",  50, 255, do_nothing)
cv2.createTrackbar("Bright high", "Sliders", 255, 255, do_nothing)
# Put 6 sliders in that window. Each line says:
#   ("slider name", "which window", starting position, highest possible value, do_nothing)
# Example: the first slider is called "Hue low", starts at 100, and can go from 0 to 179.

while True:
    got_picture, picture = camera.read()
    if not got_picture:
        print("Could not read from the camera")
        break
    # Take a picture. Stop if it fails.

    hue_low = cv2.getTrackbarPos("Hue low", "Sliders")
    hue_high = cv2.getTrackbarPos("Hue high", "Sliders")
    sat_low = cv2.getTrackbarPos("Sat low", "Sliders")
    sat_high = cv2.getTrackbarPos("Sat high", "Sliders")
    bright_low = cv2.getTrackbarPos("Bright low", "Sliders")
    bright_high = cv2.getTrackbarPos("Bright high", "Sliders")
    # Look at each slider and write down its current position.
    # This happens every time around the loop (~30 times a second),
    # which is why the mask reacts instantly when you drag.

    lowest = (hue_low, sat_low, bright_low)
    highest = (hue_high, sat_high, bright_high)
    # Group the numbers: all the "low" ones together, all the "high" ones together.

    hsv_picture = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv_picture, lowest, highest)
    # Same as step 3: convert to HSV, then check every pixel against the range.
    # Inside the range → white. Outside → black.

    cv2.imshow("Camera", picture)
    cv2.imshow("Mask", mask)
    # Show the normal video and the mask.

    key = cv2.waitKey(1)
    if key == ord("q"):
        break
    # q = quit.

    if key == ord("p"):
        print("lowest =", lowest)
        print("highest =", highest)
        print()
    # p = print the current slider numbers in the terminal.

    window_is_open = cv2.getWindowProperty("Camera", cv2.WND_PROP_VISIBLE)
    if window_is_open < 1:
        break
    # Quit if you close the Camera window with the X.

camera.release()
cv2.destroyAllWindows()