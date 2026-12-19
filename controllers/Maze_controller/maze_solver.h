#ifndef MAZE_SOLVER_H
#define MAZE_SOLVER_H

#include <stdbool.h>
#include <stdint.h>

#include "maze_mapper.h"


// ==========================================
// SOLVER ACTIONS
// ==========================================

typedef enum {

    SOLVER_ACTION_NONE,

    // Move into a discovered but unmapped exit
    SOLVER_ACTION_EXPLORE_NEW_EXIT,

    // Follow an existing mapped edge
    SOLVER_ACTION_TRAVERSE_KNOWN_EDGE,

    // Return through the DFS parent edge or bounce off a cycle back-edge
    SOLVER_ACTION_BACKTRACK,

    // All known exits have been explored
    SOLVER_ACTION_FINISHED,

    // More map information is required
    SOLVER_ACTION_NEEDS_MAP_UPDATE

} MazeSolverAction;


// ==========================================
// SOLVER DECISION
// ==========================================

typedef struct {

    bool valid;

    MazeSolverAction action;

    MazeDirection absolute_direction;

    MazeRelativeDirection relative_direction;

    // -1 means no recorded edge
    int16_t edge_id;

    // UINT16_MAX means unknown destination
    uint16_t target_node;

    bool target_known;

} MazeSolverDecision;


// ==========================================
// DFS STATE (SUPPORTS CYCLIC GRAPHS)
// ==========================================

typedef struct {

    bool initialized;

    uint16_t root_node;

    bool discovered[MAX_MAZE_NODES];

    uint16_t parent_node[MAX_MAZE_NODES];

    int16_t parent_edge[MAX_MAZE_NODES];

    // Cycle handling: when a newly explored edge closes a loop into an
    // already-discovered node, bounce back immediately along that edge.
    bool must_return_on_back_edge;
    uint16_t back_edge_target;
    int16_t back_edge_id;

} MazeDfsSolver;


// ==========================================
// TREMAUX STATE (SUPPORTS CYCLIC GRAPHS)
// ==========================================

typedef struct {

    bool initialized;

    uint16_t root_node;

    bool visited[MAX_MAZE_NODES];

    // Genuine Tremaux Rule 1: arriving at an already-visited junction on a
    // single-marked edge requires immediately turning back on that edge.
    bool must_turn_back;
    uint16_t last_from_node;
    int16_t last_edge_id;

} MazeTremauxSolver;


// ==========================================
// DFS FUNCTIONS
// ==========================================

bool maze_solver_dfs_init(
    MazeDfsSolver *solver,
    uint16_t rootNode
);


bool maze_solver_dfs_register_discovery(
    MazeDfsSolver *solver,
    const MazeMap *map,
    uint16_t parentNode,
    uint16_t childNode,
    uint16_t connectingEdge
);


bool maze_solver_dfs_select(
    const MazeMap *map,
    const MazeDfsSolver *solver,
    uint16_t currentNode,
    MazeDirection heading,
    MazeSolverDecision *decision
);


// ==========================================
// TREMAUX FUNCTIONS
// ==========================================

bool maze_solver_tremaux_init(
    MazeTremauxSolver *solver,
    uint16_t rootNode
);


bool maze_solver_tremaux_register_traversal(
    MazeTremauxSolver *solver,
    const MazeMap *map,
    uint16_t fromNode,
    uint16_t toNode,
    uint16_t connectingEdge
);


bool maze_solver_tremaux_select(
    const MazeMap *map,
    const MazeTremauxSolver *solver,
    uint16_t currentNode,
    MazeDirection heading,
    MazeSolverDecision *decision
);


// ==========================================
// SHARED SOLVER HELPERS
// ==========================================

bool maze_solver_build_direction_decision(
    MazeSolverDecision *decision,
    MazeSolverAction action,
    MazeDirection heading,
    MazeDirection direction,
    int16_t edgeId,
    bool targetKnown,
    uint16_t targetNode
);


void maze_solver_build_terminal_decision(
    MazeSolverDecision *decision,
    MazeSolverAction action
);


bool maze_solver_get_edge_target(
    const MazeMap *map,
    uint16_t currentNode,
    MazeDirection direction,
    int16_t *edgeId,
    uint16_t *targetNode
);


#endif
