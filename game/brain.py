# THINKING: the rules of tic-tac-toe and how the robot chooses a move.
# This file only DEFINES functions. main.py imports and uses them.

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
    # Prints the board in the terminal.
    print(board[0], "|", board[1], "|", board[2])
    print("--+---+--")
    print(board[3], "|", board[4], "|", board[5])
    print("--+---+--")
    print(board[6], "|", board[7], "|", board[8])
    print()


def game_status(board):
    # Returns "X" or "O" if someone won, "D" for a draw, "N" if the game goes on.
    for line in winning_lines:
        first = board[line[0]]
        second = board[line[1]]
        third = board[line[2]]
        if first != " " and first == second and second == third:
            return first

    if " " in board:
        return "N"
    else:
        return "D"


def find_winning_square(board, symbol):
    # Returns a square where "symbol" would win right now, or -1 if there's none.
    for square in range(9):
        if board[square] == " ":
            board[square] = symbol        # pretend to play here
            result = game_status(board)
            board[square] = " "           # take it back
            if result == symbol:
                return square
    return -1


def choose_our_move(board, us, opponent):
    # The robot's checklist. The first rule that works decides the move.
    square = find_winning_square(board, us)          # 1. can we win?
    if square != -1:
        return square

    square = find_winning_square(board, opponent)    # 2. block the opponent
    if square != -1:
        return square

    if board[4] == " ":                              # 3. center
        return 4

    for square in [0, 2, 6, 8]:                      # 4. corner
        if board[square] == " ":
            return square

    for square in range(9):                          # 5. anything
        if board[square] == " ":
            return square


# ---------- Self-test: only runs with "python game/brain.py" ----------
if __name__ == "__main__":
    test_board = ["O", "O", " ",
                  "X", "X", " ",
                  " ", " ", " "]
    print(choose_our_move(test_board, "O", "X"))   # expect 2
    print(choose_our_move(test_board, "X", "O"))   # expect 5