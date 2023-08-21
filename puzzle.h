#ifndef PUZZLE_H
#define PUZZLE_H

#include <string>
#include <iostream>

using namespace std;

#define MAX_STATES 362880

enum heuristicFunction{misplacedTiles, manhattanDistance};

enum direction{north, east, south, west};

class Puzzle{
        
private:

    string path;
    direction direction;
    string strBoard;
    int priority;
    int entry;
    int pathLength;
    int hCost;
    int fCost;
    int depth;
    int goalBoard[3][3];
    int x0, y0;
    int board[3][3];
    
public:

    // --------------- constructors ---------------- //

    // copy constructor - for making a deep copy of an existing state
    Puzzle(const Puzzle &p);
    // default constructor - for making a puzzle from an initial and goal state
    Puzzle(string const elements, string const goal);

    // --------------- setters ------------------ //

    inline void setDepth(int d) { depth = d; }
    inline void setEntry(int e) { entry = e; }
    inline void setPriority(int p) { priority = p; }

    // --------------- getters ------------------ //

    inline enum direction getDir() { return direction; }
    inline const string getPath() { return path; }
    inline int getDepth() { return depth; }
    inline int getPriority() { return priority; }
    inline int getEntry() { return entry; }
    inline int getLength() { return pathLength; }
    inline int getFCost() { return fCost; }
    inline int getHCost() { return hCost; }
    inline int getGCost() { return pathLength; }
    inline string getString() { return strBoard; }

    // ------------ check move functions ---------------- //

    inline bool canMoveLeft() { return (x0 > 0); }
    inline bool canMoveRight() { return (x0 < 2); }
    inline bool canMoveUp() { return (y0 > 0); }
    inline bool canMoveDown() { return (y0 < 2); }

    // for pds - not used
//    bool canMoveLeft(int maxDepth);
//    bool canMoveDown(int maxDepth);
//    bool canMoveRight(int maxDepth);
//    bool canMoveUp(int maxDepth);

    // ------------ move functions -------------- //

    Puzzle* moveUp();
    Puzzle* moveRight();
    Puzzle* moveDown();
    Puzzle* moveLeft();

    // ------------ updaters / a* functions --------- //

    int calcHeuristic(heuristicFunction hFunction);
    void updateFCost(heuristicFunction hFunction);
    void updateHCost(heuristicFunction hFunction);
    inline void updateDepth() { depth++; }

    // ----------- helpers ----------- //

    void printBoard();
    void printGoalBoard();
    bool goalMatch();
    bool stateMatch(Puzzle &other);
    string toString();
    int hash();
    int fact(int n);
};

#endif
