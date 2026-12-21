import cv2

camera = cv2.VideoCapture(0)
picture = None


def guess_color_name(hue, saturation, brightness):
    # Step 1: very dark means black, no matter the hue
    if brightness < 50:
        return "black"
        # In near-darkness every color looks black, so check this first.

    # Step 2: very little color means white or gray
    if saturation < 50:
        if brightness > 200:
            return "white"
        else:
            return "gray"
        # Low saturation means there's hardly any color in it,
        # so the hue number means nothing here.
        # Bright with no color is white, and medium with no color is gray.

    # Step 3: it has real color, so use hue (the spot on the rainbow, 0 to 179)
    if hue < 10:
        return "red"
    if hue < 22:
        return "orange"
    if hue < 35:
        return "yellow"
    if hue < 85:
        return "green"
    if hue < 130:
        return "blue"
    if hue < 170:
        return "purple"
    return "red"
        # The rainbow loops back to red at the end (170 to 179),
        # which is why red shows up at BOTH ends.


def when_mouse_is_used(what_happened, x, y, extra1, extra2):
    if what_happened == cv2.EVENT_LBUTTONDOWN:
        hsv_picture = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV)
        # Make an HSV copy of the picture.

        hsv_pixel = hsv_picture[y, x]
        hue = hsv_pixel[0]
        saturation = hsv_pixel[1]
        brightness = hsv_pixel[2]
        # Read the three numbers for the spot you clicked.

        color_name = guess_color_name(hue, saturation, brightness)
        # Ask our rules what color that is.

        print("That looks", color_name)
        print("   (hue =", hue, " saturation =", saturation, " brightness =", brightness, ")")
        print()
        # Print the name, and the numbers underneath so you can learn from them.


cv2.namedWindow("Camera")
cv2.setMouseCallback("Camera", when_mouse_is_used)

while True:
    got_picture, picture = camera.read()
    if not got_picture:
        print("Could not read from the camera")
        break

    cv2.imshow("Camera", picture)

    key = cv2.waitKey(1)
    if key == ord("q"):
        break

camera.release()
cv2.destroyAllWindows()