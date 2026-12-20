# Squares are numbered like this:
#  0 | 1 | 2
#  3 | 4 | 5
#  6 | 7 | 8

winning_lines = [
    [0, 1, 2], [3, 4, 5], [6, 7, 8],   # rows
    [0, 3, 6], [1, 4, 7], [2, 5, 8],   # columns
    [0, 4, 8], [2, 4, 6],              # diagonals
]


def show_board(board):
    print(board[0], "|", board[1], "|", board[2])
    print("--+---+--")
    print(board[3], "|", board[4], "|", board[5])
    print("--+---+--")
    print(board[6], "|", board[7], "|", board[8])
    print()


def game_status(board):
    # 1. Did anyone win?
    for line in winning_lines:
        first = board[line[0]]
        second = board[line[1]]
        third = board[line[2]]
        if first != " " and first == second and second == third:
            return first          # "X" or "O"

    # 2. Nobody won. Is the board full?
    if " " in board:
        return "N"                # keep playing
    else:
        return "D"                # draw


def find_winning_square(board, symbol):
    for square in range(9):
        if board[square] == " ":
            board[square] = symbol        # pretend to play here
            result = game_status(board)
            board[square] = " "           # take it back
            if result == symbol:
                return square
    return -1                             # no winning square


def robot_choose_square(board, me):
    # Work out who the opponent is
    if me == "O":
        opponent = "X"
    else:
        opponent = "O"

    # 1. Win if I can
    square = find_winning_square(board, me)
    if square != -1:
        return square

    # 2. Block the opponent
    square = find_winning_square(board, opponent)
    if square != -1:
        return square

    # 3. Take the center
    if board[4] == " ":
        return 4

    # 4. Take a corner
    for square in [0, 2, 6, 8]:
        if board[square] == " ":
            return square

    # 5. Take any empty square
    for square in range(9):
        if board[square] == " ":
            return square


# ---- testing area ----
board_a = ["O", "O", " ",
           "X", "X", " ",
           " ", " ", " "]
print(robot_choose_square(board_a, "O"))   # A1: predict?
print(robot_choose_square(board_a, "X"))   # A2: predict?

board_b = ["X", " ", " ",
           "X", "O", " ",
           " ", " ", " "]
print(robot_choose_square(board_b, "O"))   # B: predict?

board_c = [" "] * 9
print(robot_choose_square(board_c, "O"))   # C: predict?

board_d = [" ", " ", " ",
           " ", "X", " ",
           " ", " ", " "]
print(robot_choose_square(board_d, "O"))   # D: predict?