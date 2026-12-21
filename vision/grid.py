import cv2
# Load OpenCV, the camera and picture toolbox.

camera = cv2.VideoCapture(0)
# Connect to your laptop webcam (camera number 0).

while True:
    # Repeat forever: take a picture, draw the grid on it, show it.

    got_picture, picture = camera.read()
    if not got_picture:
        print("Could not read from the camera")
        break
    # Take a picture. If it fails, print a message and stop.

    # ---------- 1. How big is the picture? ----------
    height = picture.shape[0]
    width = picture.shape[1]
    # "picture.shape" holds the picture's size as 3 numbers, like (480, 640, 3):
    #   [0] = height: how many ROWS of pixels, top to bottom (e.g. 480)
    #   [1] = width:  how many pixels ACROSS, left to right (e.g. 640)
    #   [2] = 3: each pixel has 3 numbers (blue, green, red). Not needed here.
    # Height comes first because the picture is stored row by row
    # (the same reason reading a pixel is picture[y, x]).
    # We ask the picture instead of typing 640 and 480, so this works with ANY camera.

    # ---------- 2. How big is each of the 9 squares? ----------
    square_width = int(width / 3)
    square_height = int(height / 3)
    # Cut the picture into 3 equal parts each way.
    #   640 / 3 = 213.333...  → int() chops off the decimal → 213
    #   480 / 3 = 160.0       → int() → 160
    # Pixels must be whole numbers (there's no third of a pixel).
    # Like integer division in C++. Python's "/" always gives decimals, so we add int().
    # Result for a 640 x 480 picture: each square is 213 wide and 160 tall.

    # ---------- 3. Line style ----------
    line_color = (0, 255, 0)
    line_thickness = 2
    # Colors are written as (blue, green, red), each 0 to 255, the same order as pixels.
    #   (0, 255, 0) = green    (255, 0, 0) = blue    (0, 0, 255) = red
    #   (0, 255, 255) = yellow (green + red light)   (255, 255, 255) = white
    # Thickness is in pixels.

    # ---------- 4. Draw the grid lines ----------
    # How positions work on a picture:
    #   (0, 0) is the TOP-LEFT corner (not bottom-left like in math class)
    #   x = how far ACROSS from the left
    #   y = how far DOWN from the top (y grows downward)
    #   For 640 x 480: top-right = (640, 0), bottom-left = (0, 480), center = (320, 240)
    #
    # WARNING: drawing tools use (x, y), across first.
    #          Reading a pixel uses picture[y, x], row first.
    #          Opposite orders! Almost everyone mixes these up at least once.

    cv2.line(picture, (square_width, 0), (square_width, height), line_color, line_thickness)
    # cv2.line(which picture, start point, end point, color, thickness)
    # It draws DIRECTLY onto the picture, like a marker on a photo.
    # This line: from (213, 0) at the top to (213, 480) at the bottom.
    # x stays at 213 while y goes top to bottom → a vertical line 1/3 of the way across.

    cv2.line(picture, (2 * square_width, 0), (2 * square_width, height), line_color, line_thickness)
    # Second vertical line: from (426, 0) to (426, 480), 2/3 of the way across.

    cv2.line(picture, (0, square_height), (width, square_height), line_color, line_thickness)
    # First horizontal line: from (0, 160) at the left edge to (640, 160) at the right edge.
    # y stays at 160 while x goes left to right → a horizontal line 1/3 of the way down.

    cv2.line(picture, (0, 2 * square_height), (width, 2 * square_height), line_color, line_thickness)
    # Second horizontal line: from (0, 320) to (640, 320), 2/3 of the way down.

    # ---------- 5. Write the square numbers 0 to 8 ----------
    square_number = 0
    # Start counting at 0, the same numbering as the board in brain.py.

    for row in range(3):
        for column in range(3):
            # A loop inside a loop (like nested for loops in C++).
            # For EACH row (0, 1, 2), go through EACH column (0, 1, 2).
            # The inside runs 3 x 3 = 9 times, in reading order:
            #   row 0: columns 0, 1, 2 → squares 0, 1, 2
            #   row 1: columns 0, 1, 2 → squares 3, 4, 5
            #   row 2: columns 0, 1, 2 → squares 6, 7, 8

            text_x = column * square_width + 10
            text_y = row * square_height + 30
            # Where to write the number.
            # A square's top-left corner is at (column x square_width, row x square_height).
            # Example, square 4 (row 1, column 1):
            #   corner = (1 x 213, 1 x 160) = (213, 160)
            #   plus the push inward = (223, 190)
            # +10 and +30 move the number a bit inside the square, off the grid line.
            # (Text is placed by its BOTTOM-left corner, so +30 pushes it down enough to show fully.)

            cv2.putText(picture, str(square_number), (text_x, text_y),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 255), 2)
            # Write text on the picture:
            #   picture                  = which picture to write on
            #   str(square_number)       = the text. str() turns the NUMBER 4 into the TEXT "4"
            #                              (putText only accepts text)
            #   (text_x, text_y)         = where (bottom-left corner of the text)
            #   cv2.FONT_HERSHEY_SIMPLEX = a plain built-in font
            #   1                        = text size (2 = twice as big)
            #   (0, 255, 255)            = yellow
            #   2                        = how thick the letters are
            # The command is split over 2 lines only because it's long.
            # Python allows that while the parentheses are still open.

            square_number = square_number + 1
            # Move on to the next square's number.

    # ---------- 6. Show it ----------
    cv2.imshow("Grid", picture)
    # Show the picture, now with the grid and numbers drawn on it.

    key = cv2.waitKey(1)
    if key == ord("q"):
        break
    # Wait 1 ms (this also refreshes the window). Press q to quit.

    window_is_open = cv2.getWindowProperty("Grid", cv2.WND_PROP_VISIBLE)
    if window_is_open < 1:
        break
    # Quit if you close the window with the X.

camera.release()
cv2.destroyAllWindows()
# Give the camera back and close the window.