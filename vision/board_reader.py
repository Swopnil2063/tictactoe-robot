# SEEING: turns camera pictures into a board, and waits for valid moves.
# This file only DEFINES functions. main.py imports and uses them.

import cv2
import time

# ---------- Settings ----------
blue_lowest = (95, 80, 50)
blue_highest = (130, 255, 255)
# BLUE = X. (hue, saturation, brightness). Tune with the slider tuner if needed.

green_lowest = (30, 60, 100)
green_highest = (75, 255, 255)
# GREEN = O. Set for a light green highlighter.

piece_threshold = 0.30      # a square must be at least 30% colored to count as a piece
seconds_needed = 4.0        # the picture must stay unchanged this long to be trusted
message_every = 5.0         # while waiting, print a reminder this often


# =====================================================================
#  Drawing and reading
# =====================================================================

def draw_grid(picture):
    # Draws yellow grid lines so you can line the paper up.
    height = picture.shape[0]
    width = picture.shape[1]
    square_width = int(width / 3)
    square_height = int(height / 3)
    line_color = (0, 255, 255)

    cv2.line(picture, (square_width, 0), (square_width, height), line_color, 2)
    cv2.line(picture, (2 * square_width, 0), (2 * square_width, height), line_color, 2)
    cv2.line(picture, (0, square_height), (width, square_height), line_color, 2)
    cv2.line(picture, (0, 2 * square_height), (width, 2 * square_height), line_color, 2)


def read_board(picture):
    # Looks at one picture and returns a 9-square board list: "X", "O" or " ".
    hsv_picture = cv2.cvtColor(picture, cv2.COLOR_BGR2HSV)
    blue_mask = cv2.inRange(hsv_picture, blue_lowest, blue_highest)
    green_mask = cv2.inRange(hsv_picture, green_lowest, green_highest)

    height = picture.shape[0]
    width = picture.shape[1]
    square_width = int(width / 3)
    square_height = int(height / 3)
    total_pixels = square_width * square_height

    camera_board = []

    for row in range(3):
        for column in range(3):
            left = column * square_width
            right = left + square_width
            top = row * square_height
            bottom = top + square_height

            blue_pixels = cv2.countNonZero(blue_mask[top:bottom, left:right])
            green_pixels = cv2.countNonZero(green_mask[top:bottom, left:right])

            if blue_pixels / total_pixels > piece_threshold:
                camera_board.append("X")
            elif green_pixels / total_pixels > piece_threshold:
                camera_board.append("O")
            else:
                camera_board.append(" ")

    return camera_board


# =====================================================================
#  Helpers: small functions, each with one job
# =====================================================================

def take_picture(camera):
    # Takes one picture. If the camera fails, stops the program.
    got_picture, picture = camera.read()
    if not got_picture:
        print("Could not read from the camera")
        exit()
    return picture


def find_changed_squares(known_board, board_now):
    # Spot the difference: every square where the camera disagrees with memory.
    changed_squares = []
    for square in range(9):
        if board_now[square] != known_board[square]:
            changed_squares.append(square)
    return changed_squares


def is_legal_move(known_board, board_now, square, symbol, required_square):
    # Checks the rules one by one. Breaking ANY rule → False.

    # Rule 1: the square must have been EMPTY before.
    if known_board[square] != " ":
        return False

    # Rule 2: it must now show the EXPECTED color.
    if board_now[square] != symbol:
        return False

    # Rule 3: if a specific square was required (the robot's move), it must be that one.
    #         -1 means "any square is fine" (the opponent's move).
    if required_square != -1 and square != required_square:
        return False

    return True


def show_camera(picture):
    # Draws the grid, shows the picture, and quits if you press q.
    draw_grid(picture)
    cv2.imshow("Board camera", picture)
    key = cv2.waitKey(1)
    if key == ord("q"):
        print("Game stopped.")
        exit()


# =====================================================================
#  Main vision function: wait until exactly one legal new move appears
# =====================================================================

def wait_for_one_valid_change(camera, known_board, symbol, required_square):
    # Keeps watching until the paper is still AND exactly one legal new move appears.
    # Returns that move's square (0 to 8). It does NOT change the board itself:
    # the caller (main.py) writes the move into the real board.

    last_seen_board = []                 # what the camera saw last time
    time_it_last_changed = time.time()   # when the camera's view last changed
    last_reminder_time = time.time()     # when we last printed "Waiting..."

    while True:

        # Step 1: look at the paper.
        picture = take_picture(camera)
        board_now = read_board(picture)

        # Step 2: is the paper holding still?
        if board_now != last_seen_board:
            last_seen_board = board_now
            time_it_last_changed = time.time()

        seconds_still = time.time() - time_it_last_changed

        if seconds_still >= seconds_needed:
            paper_is_still = True
        else:
            paper_is_still = False

        # Step 3: what's different
                # Step 3: what's different from the board we remember?
        changed_squares = find_changed_squares(known_board, board_now)

        # Step 4: if still and exactly ONE square changed, check the move.
        if paper_is_still and len(changed_squares) == 1:
            square = changed_squares[0]
            if is_legal_move(known_board, board_now, square, symbol, required_square):
                return square

        # Step 5: remind the user every few seconds.
        if time.time() - last_reminder_time >= message_every:
            print("Waiting for a valid move... (camera sees", len(changed_squares), "changed squares)")
            last_reminder_time = time.time()

        # Step 6: show the camera (and quit on q).
        show_camera(picture)


# ---------- Self-test: only runs with "python vision/board_reader.py" ----------
if __name__ == "__main__":
    test_camera = cv2.VideoCapture(0)
    known_board = [" "] * 9
    expected_symbol = "X"

    print("TEST: start with an EMPTY grid. Color one square at a time,")
    print("alternating BLUE (X) and GREEN (O). Press q to stop.")
    print()

    for move_number in range(9):
        if expected_symbol == "X":
            color_name = "BLUE"
        else:
            color_name = "GREEN"

        print("Move", move_number + 1, ": color any EMPTY square", color_name)
        square = wait_for_one_valid_change(test_camera, known_board, expected_symbol, -1)
        known_board[square] = expected_symbol
        print("ACCEPTED:", expected_symbol, "in square", square + 1)
        print(known_board)
        print()

        if expected_symbol == "X":
            expected_symbol = "O"
        else:
            expected_symbol = "X"

    test_camera.release()
    cv2.destroyAllWindows()