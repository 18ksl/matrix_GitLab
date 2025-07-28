/**
 * @file pathgen.h
 * @author Kieran Lachmansingh
 * @author Jacob Chisholm
 * @brief Path Generation header file
 * @version 3.0
 * @date 2025-05-01
 * 
 * @copyright Copyright (c) 2025
 *
 */

#ifndef _PATHGEN_H_
#define _PATHGEN_H_
#include "main.h"
#include "analytic_ikin.h"
#include "collision.h"

#include "libcomm/defs/coordinates.h"
#include "libcomm/defs/definitions.h"
#include "libcomm/structs/graph.h"
#include "libcomm/structs/heap.h"
#include "libcomm/structs/stack.h"
// #include "kinematics.h"

struct pathgen{
    // Search Variables
    graph_t *pGraph;
    uint32_t start_idx;
    uint32_t target_idx;
    quaternion_t orientation;
    uint8_t hitting_end_effector;
    double q[7]; // starting joint position
    heap_t *h1, *h2;
    stack_t *node_path;

    // Grid Variables
    uint32_t *packed_grid;
    size_t    g_packed;
    cartesian_t g_max;
    size_t g_len;

    // Collision Variables
    struct pose *pPose;
    // struct kinsolution *pKsol;
    //vector_t *invalid_points;
    //size_t    n_invalid_points;
    size_t    left_point;
    size_t    right_point;

    // BFS Variables
    unsigned long *invalids; // valid points, 0 if valid, 1 if invalid
    unsigned long *checked; // whether or not a specific index has been checked for validity
    unsigned long *closed; // closed set 1 if in closed set, 0 if not in closed set
    unsigned long *open; // open set 1 if in open set, 0 if not in open set
    float * distances; // record g scores of nodes
    uint32_t * parents; // holds pointers to parent nodes
    size_t n_packed;

    // Path Variables
    size_t n_node_path;
    rpose_t * path;

    // IKIN Variables
    ickin_t ickin;
    fs_nbt_t fs_nbt;
    double *v_vals0; //[REAL_EP];
    double *v_vals1; //[REAL_EP];
    double *u_vals; //[ELBOW_POINTS];
    double *v_vals; //[ELBOW_POINTS];
};

// AML Visit Message
typedef struct __attribute__((__packed__)) vst_msg{
    float delta; // new g score

    uint32_t src_v;  // src_v is the current node we're exploring (which would become the parent)
    uint32_t dest_v; // dest_v is the neighbor we're evaluating
} vmsg;


extern void pg_init(struct pathgen *pPG);

extern void pg_solver(struct pathgen *pPG);

extern void pg_solver_multigoal(struct pathgen *pPG);

extern void pg_gen_path(struct pathgen *pPG);

extern void pg_gen_empty_path(struct pathgen *pPG);

extern bool pg_validate(struct pathgen *pPG, uint32_t idx);

extern bool pg_validate_ikin(struct pathgen *pPG, uint32_t idx);

extern void pg_validate_all(struct pathgen *pPG, uint32_t idx);
#endif


