import cv2

camera = cv2.VideoCapture(0)

# ---------- Settings ----------
blue_lowest = (100, 100, 50)
blue_highest = (130, 255, 255)
green_lowest = (40, 100, 50)
green_highest = (85, 255, 255)
# The color ranges as (hue, saturation, brightness), the same as your slider tuner.
# Replace these with YOUR tuned numbers from the sliders.
# Blue pieces = X, green pieces = O.

piece_threshold = 0.30
# How much of a square must be colored to count as a piece: 0.30 = 30%.
# Why not just "any blue pixel"? Because of noise: a few random specks
# (like the ones you saw on your walls) would create fake pieces.
# A real piece covers a big chunk of the square; specks cover almost nothing.


# ---------- Draw the grid (same as grid.py, now inside a function) ----------
def draw_grid(picture):
    height = picture.shape[0]
    width = picture.shape[1]
    square_width = int(width / 3)
    square_height = int(height / 3)
    green = (0, 255, 0)

    cv2.line(picture, (square_width, 0), (square_width, height), green, 2)
    cv2.line(picture, (2 * square_width, 0), (2 * square_width, height), green, 2)
    cv2.line(picture, (0, square_height), (width, square_height), green, 2)
    cv2.line(picture, (0, 2 * square_height), (width, 2 * square_height), green, 2)
    # Exactly the grid lines from step 5, just packed into a function,
    # so the main loop stays short and easy to read.


# ---------- Read the board ----------
def read_board(picture):
    hsv_picture = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV)
    blue_mask = cv2.inRange(hsv_picture, blue_lowest, blue_highest)
    green_mask = cv2.inRange(hsv_picture, green_lowest, green_highest)
    # Make TWO masks, like in your slider tuner:
    #   blue_mask:  white where the picture is blue,  black elsewhere
    #   green_mask: white where the picture is green, black elsewhere

    height = picture.shape[0]
    width = picture.shape[1]
    square_width = int(width / 3)
    square_height = int(height / 3)
    # The size of one grid square, the same math as in grid.py.

    board = []
    # An EMPTY list. We'll add one symbol per square, in order 0 to 8.
    # When we're done, it looks like ["X", " ", "O", " ", ...], just like brain.py's board.

    for row in range(3):
        for column in range(3):
            # Visit the 9 squares in reading order, the same double loop as grid.py.

            left = column * square_width
            right = left + square_width
            top = row * square_height
            bottom = top + square_height
            # The 4 edges of this square, in pixels.
            # Example, square 4 (row 1, column 1) on a 640 x 480 picture:
            #   left = 213, right = 426, top = 160, bottom = 320

            blue_square = blue_mask[top:bottom, left:right]
            green_square = green_mask[top:bottom, left:right]
            # CUT OUT just this square from each mask, like cropping a photo.
            # [top:bottom, left:right] means:
            #   rows from "top" up to (not including) "bottom"
            #   columns from "left" up to (not including) "right"
            # Rows first again, the same [y, x] order as reading one pixel.
            # The ":" means "from ... to ...". This is called "slicing".
            # The result is a small picture: just this one square of the mask.

            blue_pixels = cv2.countNonZero(blue_square)
            green_pixels = cv2.countNonZero(green_square)
            # Count the WHITE pixels in each cropped square.
            # "NonZero" because black = 0 and white = 255, so counting
            # "not zero" means counting white.
            # Example: blue_pixels = 15000 means 15,000 pixels in this square are blue.

            total_pixels = square_width * square_height
            # How many pixels the whole square has. Example: 213 x 160 = 34,080.

            blue_fraction = blue_pixels / total_pixels
            green_fraction = green_pixels / total_pixels
            # What part of the square is blue / green, as a fraction from 0 to 1.
            # Example: 15000 / 34080 = 0.44 → 44% of the square is blue.

            if blue_fraction > piece_threshold:
                board.append("X")
            elif green_fraction > piece_threshold:
                board.append("O")
            else:
                board.append(" ")
            # Decide what's in this square:
            #   more than 30% blue  → X
            #   more than 30% green → O
            #   otherwise           → empty
            # ".append(...)" adds one item to the END of the list
            # (like push_back on a vector in C++).
            # After all 9 squares, the list has 9 items, in order 0 to 8.

    return board
    # Hand the finished board list back to whoever asked.


# ---------- Print a board in the terminal (same as show_board in brain.py) ----------
def print_board(board):
    print(board[0], "|", board[1], "|", board[2])
    print("--+---+--")
    print(board[3], "|", board[4], "|", board[5])
    print("--+---+--")
    print(board[6], "|", board[7], "|", board[8])
    print()


# ---------- Main loop ----------
previous_board = []
# Remembers the last board we printed. It starts empty.
# We only print when the board CHANGES. Otherwise it would print
# 30 boards per second and flood the terminal.

while True:
    got_picture, picture = camera.read()
    if not got_picture:
        print("Could not read from the camera")
        break

    board = read_board(picture)
    # Look at the picture and get the 9-square board list.
    # Important: read the board BEFORE drawing the grid,
    # because the green grid lines would count as "green pieces"!

    if board != previous_board:
        print_board(board)
        previous_board = board
    # "!=" between two lists checks: is ANY item different?
    # If something changed, print the new board and remember it.

    draw_grid(picture)
    cv2.imshow("Board reader", picture)
    # Draw the grid (for us humans to see), then show the picture.

    key = cv2.waitKey(1)
    if key == ord("q"):
        break

    window_is_open = cv2.getWindowProperty("Board reader", cv2.WND_PROP_VISIBLE)
    if window_is_open < 1:
        break

camera.release()
cv2.destroyAllWindows()