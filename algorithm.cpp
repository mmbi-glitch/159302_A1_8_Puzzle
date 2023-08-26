#include "algorithm.h"
#include <vector>
#include <algorithm>
using namespace std;

// global variables

vector<Puzzle> priorityQueue;
bool expList[MAX_STATES];
int costList[MAX_STATES];
Puzzle currentState;

///////////////////////////////////////////////////////////////////////////////////////////
//
// Search Algorithm:  UC with Strict Expanded List
//
// Move Generator:  N, E, S, W
//
////////////////////////////////////////////////////////////////////////////////////////////

// comparators - as lambdas

auto comp_uc = [](Puzzle &lhs, Puzzle &rhs) {
    return lhs.getLength() > rhs.getLength();
};

auto comp_astar = [](Puzzle &lhs, Puzzle &rhs) {
    return lhs.getFCost() > rhs.getFCost();
};

// function that initializes necessary variables needed for the algorithm
void init_algo(string const initialState, string const goalState, bool aStar) {
    currentState = Puzzle(initialState, goalState);
    priorityQueue = vector<Puzzle>(1, currentState);
    if (aStar) make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
    else make_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
    fill_n(expList, MAX_STATES, false);
    fill_n(costList, MAX_STATES, -1);
}

// function that adds a child state to the queue if all requirements are met
// also removes any longer paths from the queue
// note: code is a bit messy because of the need to change between astar and uc
void add_child_state(Puzzle &childState, bool checkMove, bool aStar, int &numDeletions) {

    // first, check the move is valid and the child state is not in the expanded list
    if (checkMove && !expList[childState.hash()]) {
        // if all good, check the status of the child state - has it been explored yet? or is it a shorter path?
        // in either case, we want to add it to the queue
        if (costList[childState.hash()] == -1 ||
        ((childState.getLength() < costList[childState.hash()] && !aStar) || (childState.getFCost() < costList[childState.hash()] && aStar))) {
            // in the second case, we also want to remove the longer path first
            if (costList[childState.hash()] != -1 &&
            ((childState.getLength() < costList[childState.hash()] && !aStar) || (childState.getFCost() < costList[childState.hash()] && aStar))) {
                for (int i = 0; i < priorityQueue.size(); i++) {
                    if ((priorityQueue[i].stateMatch(childState) && priorityQueue[i].getLength() > childState.getLength() && !aStar) ||
                        (priorityQueue[i].stateMatch(childState) && priorityQueue[i].getFCost() > childState.getFCost() && aStar)) {
                        priorityQueue.erase(priorityQueue.begin() + i);
                        numDeletions++;
                        break;
                    }
                }
                // after removing an element from the middle of the heap, we need to fix it again
                if (aStar) make_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                else make_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
            }
            // add the child state to the queue, record the new shorter path in the cost list
            priorityQueue.push_back(childState);
            if (aStar) {
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_astar);
                costList[childState.hash()] = childState.getFCost();
            }
            else {
                push_heap(priorityQueue.begin(), priorityQueue.end(), comp_uc);
                costList[childState.hash()] = childState.getLength();
            }
        }
    }
}

string uc_explist(
        string const initialState,
        string const goalState,
        int &pathLength,
        int &numOfStateExpansions,
        int &maxQLength,
        float &actualRunningTime,
        int &numOfDeletionsFromMiddleOfHeap,
        int &numOfLocalLoopsAvoided,
        int &numOfAttemptedNodeReExpansions
) {
    // local variables
    string path;
    clock_t startTime;

    // start of simulation
    actualRunningTime = 0.0;
    startTime = clock();

    // S1. Initialize the algorithm (i.e. init priority queue, expanded list, cost list)
    init_algo(initialState, goalState, false);

    // S2-A. Run the algorithm until the queue becomes empty
    while (!priorityQueue.empty()) {

        // S2-B. Pull the front state off the queue
        currentState = priorityQueue.front();

        // S3. If it's the goal, stop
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

        // S6. Find all possible children that are already not in expanded list (checked later)
        Puzzle upState = *currentState.moveUp();
        Puzzle rightState = *currentState.moveRight();
        Puzzle downState = *currentState.moveDown();
        Puzzle leftState = *currentState.moveLeft();

        // S7. Add all the extended paths to front of Q.
        // If descendant state already in Q, remove the longer path and keep only shorter path to state in Q.
        // Push the states into the queue in the correct order - N, E, S, W
        add_child_state(upState, currentState.canMoveUp(), false, numOfDeletionsFromMiddleOfHeap);
        add_child_state(rightState, currentState.canMoveRight(), false, numOfDeletionsFromMiddleOfHeap);
        add_child_state(downState, currentState.canMoveDown(), false, numOfDeletionsFromMiddleOfHeap);
        add_child_state(leftState, currentState.canMoveLeft(), false, numOfDeletionsFromMiddleOfHeap);

        // keep track of the maximum queue length
        if (maxQLength < priorityQueue.size()) maxQLength = (int) priorityQueue.size();
    }

    // end of simulation
    actualRunningTime = ((float) (clock() - startTime) / CLOCKS_PER_SEC);
    return path;
}


///////////////////////////////////////////////////////////////////////////////////////////
//
// Search Algorithm:  A* with the Strict Expanded List
//
// Move Generator: N, E, S, W
//
////////////////////////////////////////////////////////////////////////////////////////////
string aStar_ExpandedList(
        string const initialState,
        string const goalState,
        int &pathLength,
        int &numOfStateExpansions,
        int &maxQLength,
        float &actualRunningTime,
        int &numOfDeletionsFromMiddleOfHeap,
        int &numOfLocalLoopsAvoided,
        int &numOfAttemptedNodeReExpansions,
        heuristicFunction heuristic
) {
    // local variables
    string path;
    clock_t startTime;

    // start of simulation
    actualRunningTime = 0.0;
    startTime = clock();

    // S1. Initialize the algorithm (i.e. init priority queue, expanded list, cost list)
    init_algo(initialState, goalState, true);

    // S2-A. Run the algorithm until the queue becomes empty
    while (!priorityQueue.empty()) {

        // S2-B. Pull the front state off the queue
        currentState = priorityQueue.front();

        // S3. If it's the goal, stop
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

        // S6. Find all possible children that are already not in expanded list (checked later)
        Puzzle upState = *currentState.moveUp();
        Puzzle rightState = *currentState.moveRight();
        Puzzle downState = *currentState.moveDown();
        Puzzle leftState = *currentState.moveLeft();

        // update the f-costs before adding to the queue
        upState.updateFCost(heuristic);
        rightState.updateFCost(heuristic);
        downState.updateFCost(heuristic);
        leftState.updateFCost(heuristic);

        // S7. Add all the extended paths to front of Q.
        // If descendant state already in Q, keep only shorter path to state in Q.
        // Push the states into the queue in the correct order - N, E, S, W
        add_child_state(upState, currentState.canMoveUp(), true, numOfDeletionsFromMiddleOfHeap);
        add_child_state(rightState, currentState.canMoveRight(), true, numOfDeletionsFromMiddleOfHeap);
        add_child_state(downState, currentState.canMoveDown(), true, numOfDeletionsFromMiddleOfHeap);
        add_child_state(leftState, currentState.canMoveLeft(), true, numOfDeletionsFromMiddleOfHeap);

        // keep track of the maximum queue length
        if (maxQLength < priorityQueue.size()) maxQLength = (int) priorityQueue.size();
    }

    // end of simulation
    actualRunningTime = ((float) (clock() - startTime) / CLOCKS_PER_SEC);
    return path;
}