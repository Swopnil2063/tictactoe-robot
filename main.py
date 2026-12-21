# MAIN: runs the game by connecting THINKING, SEEING and ACTING.
# Run from the tictactoe-robot folder:  python main.py

import cv2

from game.brain import show_board, game_status, choose_our_move
from vision.board_reader import wait_for_one_valid_change
from arm.arm_control import place_our_piece
# "from FOLDER.FILE import FUNCTION" = use a function written in another file.


def color_name_of(symbol):
    # X is blue, O is green.
    if symbol == "X":
        return "BLUE"
    else:
        return "GREEN"


def choose_robot_symbol():
    # Asks whether the robot plays X or O. Lowercase works too.
    while True:
        answer = input("Should the robot play X or O? ")
        answer = answer.upper()
        if answer == "X" or answer == "O":
            return answer
        print("Please type X or O.")


# ---------- Setup ----------
camera = cv2.VideoCapture(0)
# Open the webcam once. The vision functions borrow it.
cv2.namedWindow("Board camera")
cv2.setWindowProperty("Board camera", cv2.WND_PROP_TOPMOST, 1)
# Create the camera window right at the start and pin it ON TOP of all other windows,
# so it never hides behind VS Code while you play.
# "Board camera" must match the window name used in board_reader.py's show_camera.
# WND_PROP_TOPMOST = "always on top", and 1 = turn it on.

us = choose_robot_symbol()
if us == "X":
    opponent = "O"
else:
    opponent = "X"

print("Robot is", us, "(" + color_name_of(us) + ") and the opponent is", opponent, "(" + color_name_of(opponent) + ")")
print("Show an EMPTY grid to the camera. X goes first.")
print()

board = [" "] * 9
turn = "X"
show_board(board)

# ---------- Game loop ----------
while game_status(board) == "N":
    if turn == us:
        square = choose_our_move(board, us, opponent)               # THINK
        place_our_piece(square, color_name_of(us))                  # ACT
        wait_for_one_valid_change(camera, board, us, square)        # SEE: confirm it was placed
        board[square] = us
        print("Robot's piece confirmed in square", square + 1)
    else:
        print("Opponent's turn: color one empty square", color_name_of(opponent))
        square = wait_for_one_valid_change(camera, board, opponent, -1)   # SEE
        board[square] = opponent
        print("Opponent played square", square + 1)

    show_board(board)

    if turn == "X":
        turn = "O"
    else:
        turn = "X"

# ---------- Game over ----------
result = game_status(board)
if result == us:
    print("The robot wins!")
elif result == opponent:
    print("The opponent wins!")
else:
    print("It's a draw.")

camera.release()
cv2.destroyAllWindows()