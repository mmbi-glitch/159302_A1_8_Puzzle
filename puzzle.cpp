#include "puzzle.h"
#include  <cmath>
#include  <cassert>

using namespace std;

// --------------- constructors ------------------ //


Puzzle::Puzzle(const Puzzle &p) : path(p.path), board(), goalBoard() {
    // init board, goal board
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            board[i][j] = p.board[i][j];
            goalBoard[i][j] = p.goalBoard[i][j];
        }
    }
    // init other fields
    x0 = p.x0;
    y0 = p.y0;
    entry = p.entry;
    priority = p.priority;
    direction = p.direction;
//    path = p.path;
    pathLength = p.pathLength;
    hCost = p.hCost;
    fCost = p.fCost;
    strBoard = toString();
    depth = p.depth;
}

Puzzle::Puzzle(string const elements, string const goal) : board(), goalBoard() {

    // init the board
    int n = 0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            board[i][j] = elements[n] - '0';
            if (board[i][j] == 0) {
                x0 = j;
                y0 = i;
            }
            n++;
        }
    }

    // init the goal board
    n = 0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            goalBoard[i][j] = goal[n] - '0';
            n++;
        }
    }
    // init other fields
    path = "";
    direction = north;
    priority = 0;
    entry = 0;
    pathLength = 0;
    hCost = 0;
    fCost = 0;
    depth = 0;
    strBoard = toString();
}

// ---------- check move functions - for pds ------------ //

//bool Puzzle::canMoveLeft(int maxDepth) {
//
//    bool m = false;
//    //put your implementations here
//    return m;
//}
//
//bool Puzzle::canMoveRight(int maxDepth) {
//
//    bool m = false;
//    //put your implementations here
//    return m;
//}
//
//
//bool Puzzle::canMoveUp(int maxDepth) {
//
//    bool m = false;
//    //put your implementations here
//    return m;
//}
//
//bool Puzzle::canMoveDown(int maxDepth) {
//
//    bool m = false;
//    //put your implementations here
//    return m;
//}

// ------------------ move functions ------------------- //

Puzzle *Puzzle::moveLeft() {
    // create a copy of the current state
    auto *p = new Puzzle(*this);
    // change fields only if move is possible
    if (canMoveLeft()) {
        p->board[y0][x0] = p->board[y0][x0 - 1];
        p->board[y0][x0 - 1] = 0;
        p->x0--;
        p->path = path + "L";
        p->pathLength = pathLength + 1;
        p->depth = depth + 1;
        p->direction = west;
    }
    p->strBoard = p->toString();
    return p;
}


Puzzle *Puzzle::moveRight() {
    // create a copy of the current state
    auto *p = new Puzzle(*this);
    // change fields only if move is possible
    if (canMoveRight()) {
        p->board[y0][x0] = p->board[y0][x0 + 1];
        p->board[y0][x0 + 1] = 0;
        p->x0++;
        p->path = path + "R";
        p->pathLength = pathLength + 1;
        p->depth = depth + 1;
        p->direction = east;
    }
    p->strBoard = p->toString();
    return p;
}


Puzzle *Puzzle::moveUp() {
    // create a copy of the current state
    auto *p = new Puzzle(*this);
    // change fields only if move is possible
    if (canMoveUp()) {
        p->board[y0][x0] = p->board[y0 - 1][x0];
        p->board[y0 - 1][x0] = 0;
        p->y0--;
        p->path = path + "U";
        p->pathLength = pathLength + 1;
        p->depth = depth + 1;
        p->direction = north;
    }
    p->strBoard = p->toString();

    return p;

}

Puzzle *Puzzle::moveDown() {
    // create a copy of the current state
    Puzzle *p = new Puzzle(*this);
    // change fields only if move is possible
    if (y0 < 2) {
        p->board[y0][x0] = p->board[y0 + 1][x0];
        p->board[y0 + 1][x0] = 0;
        p->y0++;
        p->path = path + "D";
        p->pathLength = pathLength + 1;
        p->depth = depth + 1;
        p->direction = south;
    }
    p->strBoard = p->toString();
    return p;
}

// --------------- updaters / a* functions -------------- //

void Puzzle::updateHCost(heuristicFunction hFunction) {
    hCost = calcHeuristic(hFunction);
}

void Puzzle::updateFCost(heuristicFunction hFunction) {
    updateHCost(hFunction);
    fCost = pathLength + hCost;
}

int Puzzle::calcHeuristic(heuristicFunction hFunction) {
    int sum = 0;
    int h = 0;
    int numOfMisplacedTiles = 0;
    switch (hFunction) {
        case misplacedTiles:
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    if ((j == x0 && i == y0)) {
                        continue;
                    }
                    if (board[i][j] != goalBoard[i][j]) {
                        numOfMisplacedTiles++;
                    }
                }
            }
            h = numOfMisplacedTiles;
            break;
        case manhattanDistance:
            string boardPos[9]{};
            string goalPos[9]{};
            // first, have to find out where the numbers are in the goal board and current board
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    boardPos[board[i][j]] = to_string(i) + to_string(j);
                    goalPos[goalBoard[i][j]] = to_string(i) + to_string(j);
                }
            }
            // next, calc manhattan distance, don't include blank tile
            for (int i = 1; i < 9; i++) {
                sum += (abs((boardPos[i][1] - '0') - (goalPos[i][1] - '0'))
                        + abs((boardPos[i][0] - '0') - (goalPos[i][0] - '0')));
            }
            h = sum;
            break;
    };
    return h;
}

// ---------------------- helpers -------------------- //

string Puzzle::toString() {
    int n;
    string stringPath;
    n = 0;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            stringPath.insert(stringPath.end(), board[i][j] + '0');
            n++;
        }
    }
    return stringPath;
}

bool Puzzle::goalMatch() {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            if (board[i][j] != goalBoard[i][j]) {
                return false;
            }
        }
    }
    return true;
}

bool Puzzle::stateMatch(Puzzle &other) {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            if (board[i][j] != other.board[i][j]) {
                return false;
            }
        }
    }
    return true;
}

void Puzzle::printBoard() {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cout << board[i][j] << " ";
        }
        cout << endl;
    }
    cout << endl;
}

void Puzzle::printGoalBoard() {
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            cout << goalBoard[i][j] << " ";
        }
        cout << endl;
    }
    cout << endl;
}

// factorial
int Puzzle::fact(int n) {
    if (n == 1) {
        return 1;
    }
    return n * fact(n - 1);
}


int Puzzle::hash() {
    string key = strBoard;
    int hash = 0;
    while (key.length() > 1) {
        int smaller = 0;
        for (int i = 1; i < key.length(); i++) {
            if ((int) key[i] < (int) key[0]) {
                smaller++;
            }
        }
        hash += smaller * fact((int) key.length() - 1);
        key = key.substr(1, key.length() - 1);
    }
//    cout << "HASH = " << hash << endl;
    return hash;
}