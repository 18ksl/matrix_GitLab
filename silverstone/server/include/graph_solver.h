/**
 * @file graph_solver.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief MPI program to solve a CSR Graph
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _GRAPH_SOLVER_H_
#define _GRAPH_SOLVER_H_

#include "graph.h"

/**
 * @brief MPI Graph Solver
 *
 * @param pGraph pointer to graph to solve
 * @param pNodes pointer to pointer to store list of nodes
 * @returns length of list of graph nodes (path)
 */

extern int graph_solve(graph_t *pGraph, int start_idx, int target_idx, int **pNodes);

#endif
