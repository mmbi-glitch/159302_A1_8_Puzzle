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
    bool expandedList[MAX_STATES];
    int shortestPathList[MAX_STATES];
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
    fill_n(expandedList, MAX_STATES, false);
    fill_n(shortestPathList, MAX_STATES, -1);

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

        if (expandedList[currentState.hash()]) {
            numOfAttemptedNodeReExpansions++;
            continue;
        }

        // S5-B. Otherwise, add state to expanded list
        expandedList[currentState.hash()] = true;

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

        bool shorterPathExists = false;

        // Push the states into the queue in the correct order - N, E, S, W
        if (currentState.canMoveUp() && !expandedList[upState.hash()]) {
            if (shortestPathList[upState.hash()] == -1 ||
                upState.getLength() < shortestPathList[upState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[upState.hash()] != -1 &&
                    upState.getLength() < shortestPathList[upState.hash()]) {
                    shorterPathExists = true;
                }
                priorityQueue.push_back(upState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                shortestPathList[upState.hash()] = upState.getLength();
            }
        }
        if (currentState.canMoveRight() && !expandedList[rightState.hash()]) {
            if (shortestPathList[rightState.hash()] == -1 ||
                rightState.getLength() < shortestPathList[rightState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[rightState.hash()] != -1 &&
                    rightState.getLength() < shortestPathList[rightState.hash()]) {
                    shorterPathExists = true;
                }
                priorityQueue.push_back(rightState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                shortestPathList[rightState.hash()] = rightState.getLength();

            }
        }
        if (currentState.canMoveDown() && !expandedList[downState.hash()]) {
            if (shortestPathList[downState.hash()] == -1 ||
                downState.getLength() < shortestPathList[downState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if ((shortestPathList[downState.hash()] != -1 &&
                     downState.getLength() < shortestPathList[downState.hash()])) {
                    shorterPathExists = true;
                }
                priorityQueue.push_back(downState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                shortestPathList[downState.hash()] = downState.getLength();
            }
        }
        if (currentState.canMoveLeft() && !expandedList[leftState.hash()]) {
            if (shortestPathList[leftState.hash()] == -1 ||
                leftState.getLength() < shortestPathList[leftState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[leftState.hash()] != -1 &&
                    leftState.getLength() < shortestPathList[leftState.hash()]) {
                    shorterPathExists = true;
                }
                priorityQueue.push_back(leftState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                shortestPathList[leftState.hash()] = leftState.getLength();
            }
        }

        // if any shorter paths exist, remove the longer ones from the queue - room for optimization
        // TODO: Check for bugs
        if (shorterPathExists) {
            for (int i = 0; i < priorityQueue.size(); i++) {
                if (priorityQueue[i].getLength() > shortestPathList[upState.hash()] ||
                    priorityQueue[i].getLength() > shortestPathList[rightState.hash()] ||
                    priorityQueue[i].getLength() > shortestPathList[downState.hash()] ||
                    priorityQueue[i].getLength() > shortestPathList[leftState.hash()]
                        ) {
                    // keep track of elements removed from the middle of the heap
                    numOfDeletionsFromMiddleOfHeap++;
                    priorityQueue.erase(priorityQueue.begin() + i);
                }
            }
            // fix the heap again after removing elements
            make_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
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
    bool expandedList[MAX_STATES];
    int shortestPathList[MAX_STATES];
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
    fill_n(expandedList, MAX_STATES, false);
    fill_n(shortestPathList, MAX_STATES, -1);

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

        if (expandedList[currentState.hash()]) {
            numOfAttemptedNodeReExpansions++;
            continue;
        }

        // S5-B. Otherwise, add state to expanded list
        expandedList[currentState.hash()] = true;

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

        // update the f-costs before adding to the queue
        upState.updateFCost(heuristic);
        rightState.updateFCost(heuristic);
        downState.updateFCost(heuristic);
        leftState.updateFCost(heuristic);

        // S7. Add all the extended paths to front of Q. If descendant state
        // already in Q, keep only shorter path to state in Q.

        // let's try a strict expanded list first
        // Assume we are adding node1 to Q and node2 is present in Expanded List
        // with node1.state = node2.state.
        // node1 may be a shorter path to that state.
        // Do NOT add node1 to Q.
        // NO good

         bool shorterPathExists = false;
         bool shUpExists = false;
        bool shRightExists = false;
        bool shDownExists = false;
        bool shLeftExists = false;

        // If (node1.path_length < node2.path_length), then
        // 1. Delete node2 from Expanded List
        // 2. Add node1 to Q.

        // Push the states into the queue in the correct order - N, E, S, W
        if (currentState.canMoveUp() && !expandedList[upState.hash()]) {
            if (shortestPathList[upState.hash()] == -1 || upState.getFCost() < shortestPathList[upState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[upState.hash()] != -1 && upState.getFCost() < shortestPathList[upState.hash()]) {
//                    expandedList[upState.hash()] = false;
                    shUpExists = true;
                    shorterPathExists = true;
                }
                priorityQueue.push_back(upState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                shortestPathList[upState.hash()] = upState.getFCost();
            }
        }
        if (currentState.canMoveRight() && !expandedList[rightState.hash()]) {
            if (shortestPathList[rightState.hash()] == -1 || rightState.getFCost() < shortestPathList[rightState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[rightState.hash()] != -1 && rightState.getFCost() < shortestPathList[rightState.hash()]) {
//                    expandedList[rightState.hash()] = false;
                    shRightExists = true;
                    shorterPathExists = true;
                }
                priorityQueue.push_back(rightState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                shortestPathList[rightState.hash()] = rightState.getFCost();
            }
        }
        if (currentState.canMoveDown() && !expandedList[downState.hash()]) {
            if (shortestPathList[downState.hash()] == -1 || downState.getFCost() < shortestPathList[downState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[downState.hash()] != -1 && downState.getFCost() < shortestPathList[downState.hash()]) {
//                    expandedList[downState.hash()] = false;
                    shDownExists = true;
                    shorterPathExists = true;
                }
                priorityQueue.push_back(downState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                shortestPathList[downState.hash()] = downState.getFCost();
            }
        }
        if (currentState.canMoveLeft() && !expandedList[leftState.hash()]) {
            if (shortestPathList[leftState.hash()] == -1 || leftState.getFCost() < shortestPathList[leftState.hash()]) {
                // keep track of whether a shorter path is being added to the queue
                if (shortestPathList[leftState.hash()] != -1 && leftState.getFCost() < shortestPathList[leftState.hash()]) {
//                    expandedList[leftState.hash()] = false;
                    shLeftExists = true;
                    shorterPathExists = true;
                }
                priorityQueue.push_back(leftState);
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                shortestPathList[leftState.hash()] = leftState.getFCost();
            }
        }



        if (shorterPathExists) {
            if (shUpExists) {
                for (int i = 0; i < priorityQueue.size(); i++) {
                    if (priorityQueue[i].getFCost() > shortestPathList[upState.hash()]) {
                        // keep track of elements removed from the middle of the heap
                        numOfDeletionsFromMiddleOfHeap++;
                        priorityQueue.erase(priorityQueue.begin() + i);
                        break;
                    }
                }
            }

            if (shRightExists) {
                for (int i = 0; i < priorityQueue.size(); i++) {
                    if (priorityQueue[i].getFCost() > shortestPathList[rightState.hash()]) {
                        // keep track of elements removed from the middle of the heap
                        numOfDeletionsFromMiddleOfHeap++;
                        priorityQueue.erase(priorityQueue.begin() + i);
                        break;
                    }
                }
            }

            if (shDownExists) {
                for (int i = 0; i < priorityQueue.size(); i++) {
                    if (priorityQueue[i].getFCost() > shortestPathList[downState.hash()]) {
                        // keep track of elements removed from the middle of the heap
                        numOfDeletionsFromMiddleOfHeap++;
                        priorityQueue.erase(priorityQueue.begin() + i);
                        break;
                    }
                }
            }

            if (shLeftExists) {
                for (int i = 0; i < priorityQueue.size(); i++) {
                    if (priorityQueue[i].getFCost() > shortestPathList[leftState.hash()]) {
                        // keep track of elements removed from the middle of the heap
                        numOfDeletionsFromMiddleOfHeap++;
                        priorityQueue.erase(priorityQueue.begin() + i);
                        break;
                    }
                }
            }

//            // fix the heap again after removing elements
            make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
        }

        // keep track of the maximum queue length
        if (maxQLength < priorityQueue.size()) {
            maxQLength = (int) priorityQueue.size();
        }

        entries++;

    }

    // end of simulation
    actualRunningTime = ((float) (clock() - startTime) / CLOCKS_PER_SEC);
    return path;

}