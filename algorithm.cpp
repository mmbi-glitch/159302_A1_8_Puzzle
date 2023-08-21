#include "algorithm.h"
#include <vector>
#include <algorithm>

using namespace std;

///////////////////////////////////////////////////////////////////////////////////////////
//
// Search Algorithm:  UC with Strict Expanded List
//
// Move Generator:  N-E-S-W
//
////////////////////////////////////////////////////////////////////////////////////////////

// comparators - as lambdas

auto comp_uc = [](Puzzle &lhs, Puzzle &rhs) {
    // what I don't get it is why the least recent entry is chosen first in case of a tie???

    // sort by minimum length first, then by minimum entry - smaller space complexity
    return lhs.getLength() > rhs.getLength() && lhs.getEntry() > rhs.getEntry();

    // sort by minimum entry first, then by minimum path length - higher space complexity
//    return lhs.getEntry() > rhs.getEntry() && lhs.getLength() > rhs.getLength();
};

auto comp_astar = [](Puzzle &lhs, Puzzle &rhs) {
    return lhs.getFCost() > rhs.getFCost();
};

void print_state(Puzzle &state) {
    cout << "ENTRY = " << state.getEntry() << endl;
    cout << "PRIORITY = " << state.getPriority() << endl;
    cout << "G COST = " << state.getGCost() << endl;
    cout << "H COST = " << state.getHCost() << endl;
    cout << "F COST = " << state.getFCost() << endl;
    switch (state.getDir()) {
        case north:
            cout << "DIR = N" << endl;
            break;
        case east:
            cout << "DIR = E" << endl;
            break;
        case south:
            cout << "DIR = S" << endl;
            break;
        case west:
            cout << "DIR = W" << endl;
            break;
    }
    state.printBoard();
    cout << endl;
}

void print_pq(vector<Puzzle> &pq) {
    for (auto state: pq) {
        cout << "ENTRY = " << state.getEntry() << endl;
        cout << "PRIORITY = " << state.getPriority() << endl;
        cout << "G COST = " << state.getGCost() << endl;
        cout << "H COST = " << state.getHCost() << endl;
        cout << "F COST = " << state.getFCost() << endl;
        switch (state.getDir()) {
            case north:
                cout << "DIR = N" << endl;
                break;
            case east:
                cout << "DIR = E" << endl;
                break;
            case south:
                cout << "DIR = S" << endl;
                break;
            case west:
                cout << "DIR = W" << endl;
                break;
        }
        state.printBoard();
        cout << endl;
    }
}

string uc_explist(string const initialState, string const goalState, int &pathLength, int &numOfStateExpansions,
                  int &maxQLength,
                  float &actualRunningTime, int &numOfDeletionsFromMiddleOfHeap, int &numOfLocalLoopsAvoided,
                  int &numOfAttemptedNodeReExpansions) {

    // local variables
    vector<Puzzle> priorityQueue;
    bool expList[MAX_STATES];
    int costList[MAX_STATES];
    int priority = MAX_STATES;
    int entries = 0;
    string path;
    clock_t startTime;
    Puzzle currentState = Puzzle(initialState, goalState);

    // start of simulation
    actualRunningTime = 0.0;
    startTime = clock();

    // S1. Initialize priority queue (with start state), expanded list (with all false), shortest path list (with all -1)
    priorityQueue = vector<Puzzle>(1, currentState);
    make_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
    fill_n(expList, MAX_STATES, false);
    fill_n(costList, MAX_STATES, -1);

    // S2-A. Run the algorithm until the queue becomes empty
    while (!priorityQueue.empty()) {

        // S2-B. Pull the front state off the queue
        currentState = priorityQueue.front();

        // S3. If it's the goal, return the current state
        if (currentState.goalMatch()) {
            pathLength = currentState.getLength();
            path = currentState.getPath();
            break;
        }

        // keep track of the number of state expansions - each time a state is pulled off the queue
        numOfStateExpansions++;

        // S4. Otherwise, remove from the queue
        pop_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
        priorityQueue.pop_back();

        // S5-A. If state is in expanded, go back to start

        if (expList[currentState.hash()]) {
            numOfAttemptedNodeReExpansions++;
            continue;
        }

        // S5-B. Otherwise, add state to expanded list
        expList[currentState.hash()] = true;

        // S6. Find all possible children that are already not in expanded list

        Puzzle upState = *currentState.moveUp();
        Puzzle rightState = *currentState.moveRight();
        Puzzle downState = *currentState.moveDown();
        Puzzle leftState = *currentState.moveLeft();

        // keep track of which step in the simulation the states entered the queue
        upState.setEntry(entries);
        rightState.setEntry(entries);
        downState.setEntry(entries);
        leftState.setEntry(entries);

        // S7. Add all the extended paths to front of Q. If descendant state
        // already in Q, keep only shorter path to state in Q.

        bool shorterUp = false;
        bool shorterRight = false;
        bool shorterDown = false;
        bool shorterLeft = false;

        // Push the states into the queue in the correct order - N, E, S, W
        if (currentState.canMoveUp() && !expList[upState.hash()]) {
            if (costList[upState.hash()] == -1 ||
                upState.getLength() < costList[upState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[upState.hash()] != -1 &&
                    upState.getLength() < costList[upState.hash()]) {
                    shorterUp = true;
                }
                priorityQueue.push_back(upState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                costList[upState.hash()] = upState.getLength();
            }
        }
        if (currentState.canMoveRight() && !expList[rightState.hash()]) {
            if (costList[rightState.hash()] == -1 ||
                rightState.getLength() < costList[rightState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[rightState.hash()] != -1 &&
                    rightState.getLength() < costList[rightState.hash()]) {
                    shorterRight = true;
                }
                priorityQueue.push_back(rightState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                costList[rightState.hash()] = rightState.getLength();

            }
        }
        if (currentState.canMoveDown() && !expList[downState.hash()]) {
            if (costList[downState.hash()] == -1 ||
                downState.getLength() < costList[downState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if ((costList[downState.hash()] != -1 &&
                     downState.getLength() < costList[downState.hash()])) {
                    shorterDown = true;
                }
                priorityQueue.push_back(downState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                costList[downState.hash()] = downState.getLength();
            }
        }
        if (currentState.canMoveLeft() && !expList[leftState.hash()]) {
            if (costList[leftState.hash()] == -1 ||
                leftState.getLength() < costList[leftState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[leftState.hash()] != -1 &&
                    leftState.getLength() < costList[leftState.hash()]) {
                    shorterLeft = true;
                }
                priorityQueue.push_back(leftState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                costList[leftState.hash()] = leftState.getLength();
            }
        }

        // if any shorter paths exist, remove the longer ones from the queue - room for optimization
        if (shorterUp || shorterRight || shorterDown || shorterLeft) {
            auto it = priorityQueue.begin();
            while (it != priorityQueue.end())
            {
                if ((it->stateMatch(upState) && it->getFCost() > costList[upState.hash()] && shorterUp) ||
                    (it->stateMatch(rightState) && it->getFCost() > costList[rightState.hash()] && shorterRight) ||
                    (it->stateMatch(downState) && it->getFCost() > costList[downState.hash()] && shorterDown) ||
                    (it->stateMatch(leftState) && it->getFCost() > costList[leftState.hash()] && shorterLeft)) {
                    numOfDeletionsFromMiddleOfHeap++;
                    // since erase invalidates the iterator, use returned iterator
                    it = priorityQueue.erase(it);
                }
                else {
                    it++;
                }
            }
            make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
        }

        entries++;
    }

    // keep track of the maximum queue length
    if (maxQLength < priorityQueue.size()) {
        maxQLength = (int) priorityQueue.size();
    }

    // end of simulation
    actualRunningTime = ((float) (clock() - startTime) / CLOCKS_PER_SEC);
    return path;

}


///////////////////////////////////////////////////////////////////////////////////////////
//
// Search Algorithm:  A* with the Strict Expanded List
//
// Move Generator:  
//
////////////////////////////////////////////////////////////////////////////////////////////
string aStar_ExpandedList(string const initialState, string const goalState, int &pathLength, int &numOfStateExpansions,
                          int &maxQLength,
                          float &actualRunningTime, int &numOfDeletionsFromMiddleOfHeap, int &numOfLocalLoopsAvoided,
                          int &numOfAttemptedNodeReExpansions, heuristicFunction heuristic) {
// local variables
    vector<Puzzle> priorityQueue;
    bool expList[MAX_STATES];
    int costList[MAX_STATES];
    int priority = MAX_STATES;
    int entries = 0;
    string path;
    clock_t startTime;
    Puzzle currentState = Puzzle(initialState, goalState);

    // start of simulation
    actualRunningTime = 0.0;
    startTime = clock();

    // S1. Initialize priority queue (with start state), expanded list (with all false), shortest path list (with all -1)
    priorityQueue = vector<Puzzle>(1, currentState);
    make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
    fill_n(expList, MAX_STATES, false);
    fill_n(costList, MAX_STATES, -1);

    // S2-A. Run the algorithm until the queue becomes empty
    while (!priorityQueue.empty()) {

        // S2-B. Pull the front state off the queue
        currentState = priorityQueue.front();

        // S3. If it's the goal, return the current state
        if (currentState.goalMatch()) {
            pathLength = currentState.getLength();
            path = currentState.getPath();
            break;
        }

        // keep track of the number of state expansions - each time a state is pulled off the queue
        numOfStateExpansions++;

        // S4. Otherwise, remove from the queue
        pop_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
        priorityQueue.pop_back();

        // S5-A. If state is in expanded, go back to start
        if (expList[currentState.hash()]) {
            numOfAttemptedNodeReExpansions++;
            continue;
        }

        // S5-B. Otherwise, add state to expanded list
        expList[currentState.hash()] = true;

        // S6. Find all possible children that are already not in expanded list
        Puzzle upState = *currentState.moveUp();
        Puzzle rightState = *currentState.moveRight();
        Puzzle downState = *currentState.moveDown();
        Puzzle leftState = *currentState.moveLeft();

        // update the f-costs before adding to the queue
        upState.updateFCost(heuristic);
        rightState.updateFCost(heuristic);
        downState.updateFCost(heuristic);
        leftState.updateFCost(heuristic);

        // S7. Add all the extended paths to front of Q. If descendant state
        // already in Q, keep only shorter path to state in Q.

        bool shorterUp = false;
        bool shorterRight = false;
        bool shorterDown = false;
        bool shorterLeft = false;

        // Push the states into the queue in the correct order - N, E, S, W
        if (currentState.canMoveUp() && !expList[upState.hash()]) {
            if (costList[upState.hash()] == -1 || upState.getFCost() < costList[upState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[upState.hash()] != -1 && upState.getFCost() < costList[upState.hash()]) {
                    shorterUp = true;
                }
                priorityQueue.push_back(upState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                costList[upState.hash()] = upState.getFCost();
            }
        }
        if (currentState.canMoveRight() && !expList[rightState.hash()]) {
            if (costList[rightState.hash()] == -1 || rightState.getFCost() < costList[rightState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[rightState.hash()] != -1 && rightState.getFCost() < costList[rightState.hash()]) {
                    shorterRight = true;
                }
                priorityQueue.push_back(rightState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                costList[rightState.hash()] = rightState.getFCost();

            }
        }
        if (currentState.canMoveDown() && !expList[downState.hash()]) {
            if (costList[downState.hash()] == -1 || downState.getFCost() < costList[downState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[downState.hash()] != -1 && downState.getFCost() < costList[downState.hash()]) {
                    shorterDown = true;
                }
                priorityQueue.push_back(downState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                costList[downState.hash()] = downState.getFCost();

            }
        }
        if (currentState.canMoveLeft() && !expList[leftState.hash()]) {
            if (costList[leftState.hash()] == -1 || leftState.getFCost() < costList[leftState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (costList[leftState.hash()] != -1 && leftState.getFCost() < costList[leftState.hash()]) {
                    shorterLeft = true;
                }
                priorityQueue.push_back(leftState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                costList[leftState.hash()] = leftState.getFCost();
            }
        }

        // if any shorter paths exist, remove the longer ones from the queue - room for optimization
        if (shorterUp || shorterRight || shorterDown || shorterLeft) {
            auto it = priorityQueue.begin();
            while (it != priorityQueue.end())
            {
                if ((it->stateMatch(upState) && it->getFCost() > costList[upState.hash()] && shorterUp) ||
                    (it->stateMatch(rightState) && it->getFCost() > costList[rightState.hash()] && shorterRight) ||
                    (it->stateMatch(downState) && it->getFCost() > costList[downState.hash()] && shorterDown) ||
                    (it->stateMatch(leftState) && it->getFCost() > costList[leftState.hash()] && shorterLeft)) {
                    numOfDeletionsFromMiddleOfHeap++;
                    // since erase invalidates the iterator, use returned iterator
                    it = priorityQueue.erase(it);
                }
                // increment only if the iterator has not been invalidated
                else {
                    it++;
                }
            }
            make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
        }


        // keep track of the maximum queue length
        if (maxQLength < priorityQueue.size()) {
            maxQLength = (int) priorityQueue.size();
        }

//        cout << endl << "<<<<< ENTRY #" << entries << " >>>>>>" << endl;
//
//        cout << endl << "<<<<< CURRENT STATE >>>>>>" << endl;
//
//        print_state(currentState);
//
//        cout << endl << "<<<<< STATE OF QUEUE (" << priorityQueue.size() << ") >>>>>>" << endl;
//
//        print_pq(priorityQueue);

//        getchar();

        entries++;


    }

    // end of simulation
    actualRunningTime = ((float) (clock() - startTime) / CLOCKS_PER_SEC);
    return path;

}

// debug notes:
// 1. be careful when erasing while iterating
// 2.