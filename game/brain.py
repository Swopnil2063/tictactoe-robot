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
    # Returns "X" or "O" if someone won, "D" for a draw, "N" if the game goes on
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
    # Returns a square where "symbol" would win right now, or -1 if there's none
    for square in range(9):
        if board[square] == " ":
            board[square] = symbol        # pretend to play here
            result = game_status(board)
            board[square] = " "           # take it back
            if result == symbol:
                return square
    return -1


# ================= CHANGED AND NEW FROM HERE DOWN =================

def choose_our_move(board, us, opponent):
    # The robot's brain: decides where WE (the robot) should play.
    # Same 5-rule checklist as before, but now it's told both symbols,
    # instead of working out the opponent itself.

    square = find_winning_square(board, us)          # 1. can WE win right now?
    if square != -1:
        return square

    square = find_winning_square(board, opponent)    # 2. can the OPPONENT win next turn? block it
    if square != -1:
        return square

    if board[4] == " ":                              # 3. take the center
        return 4

    for square in [0, 2, 6, 8]:                      # 4. take a corner
        if board[square] == " ":
            return square

    for square in range(9):                          # 5. take anything left
        if board[square] == " ":
            return square


def place_our_piece(square):
    # Makes OUR move happen in the real world.
    # For now it only announces it, and a human places the robot's piece for it.
    # LATER: this tells the arm to pick up a piece and place it.
    print("Robot plays square", square + 1)
    # +1 turns the computer's 0 to 8 into human 1 to 9.


def see_opponent_move(board):
    # Finds out where the OPPONENT played. The robot doesn't choose this;
    # it only OBSERVES it.
    # For now: you type the square the opponent played in.
    # LATER: the camera notices which empty square just got a new piece,
    # and returns that square instead. Nothing else in the program changes.

    while True:
        answer = input("Opponent's move (1-9): ")
        # input() shows the message and WAITS until something is typed and Enter is pressed.
        # It always gives back TEXT: typing 5 gives "5", not the number 5.

        if not answer.isdigit():
            print("Please type a number.")
            continue
        # .isdigit() → is the text made only of digits? ("5" yes, "five" no)
        # If not, complain, and "continue" jumps back to the top to ask again.

        square = int(answer) - 1
        # int() turns "5" into the number 5. Minus 1 converts human 1-9 to board 0-8.

        if square < 0 or square > 8:
            print("Pick a number from 1 to 9.")
        elif board[square] != " ":
            print("That square is taken.")
        else:
            return square
        # Out of range or already taken → ask again. Otherwise it's valid: return it.


def choose_robot_symbol():
    # Asks whether the robot should play X or O, at the start of the game.
    while True:
        answer = input("Should the robot play X or O? ")
        answer = answer.upper()
        # .upper() turns the text into CAPITAL letters, so typing "x" also works:
        #   "x" → "X"     "o" → "O"     "X" stays "X"
        if answer == "X" or answer == "O":
            return answer
        print("Please type X or O.")
        # Anything else → complain and ask again.


# ---------- Game setup ----------
us = choose_robot_symbol()
# Ask which side the robot plays. "us" = the robot's symbol.

if us == "X":
    opponent = "O"
else:
    opponent = "X"
# The opponent gets the other symbol.

print("Robot is", us, "and the opponent is", opponent)
print("X goes first.")
print()

board = [" "] * 9
# A fresh, empty board.

turn = "X"
# Whose turn it is right now. X always goes first.

show_board(board)

# ---------- The game loop ----------
while game_status(board) == "N":
    # Keep going while nobody has won and the board isn't full.

    if turn == us:
        square = choose_our_move(board, us, opponent)
        board[square] = us
        place_our_piece(square)
        # OUR turn: think, record our move on the board, make it happen.
    else:
        square = see_opponent_move(board)
        board[square] = opponent
        # OPPONENT's turn: find out where they played, and record it.
        # We don't decide this move; we just notice it.

    show_board(board)

    if turn == "X":
        turn = "O"
    else:
        turn = "X"
    # Switch turns.

# ---------- Game over ----------
result = game_status(board)

if result == us:
    print("The robot wins!")
elif result == opponent:
    print("The opponent wins!")
else:
    print("It's a draw.")