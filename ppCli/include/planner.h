/**
 * @file planner.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Path Planner Algorithm
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#ifndef _PLANNER_H_
#define _PLANNER_H_

#include "grid.h"
#include "csr.h"

typedef struct {
    int* endeffector;
    int* elbow;
    size_t len;
} path_t;

/**
 * @brief Dijkstra's Algorithm to pathplan the end effector
 *
 * @param graph Graph to search
 * @param start_idx Node to start the search at 
 * @return Array containing the parent node for any given node
 */
extern path_t * planner_path(CSR_t *graph, int start_idx);

/**
 * @brief Dijkstra's Algorithm to pathplan the end effector
 *
 * @param graph Graph to search
 * @param start_idx Node to start the search at 
 * @return Array containing the parent node for any given node
 */
extern int* planner_path_parents(CSR_t *graph, int start_idx);

/**
 * @brief Convert a 3D grid into a CSR Graph
 *
 * @param grid Grid to convert
 * @param graph Initialized CSR Graph
 * @return The number of Verticies added
 */
extern int planner_conversion(grid_t *grid, CSR_t *graph);

/**
 * @brief Generate a path from the parents array
 * 
 * @param parents 
 * @param start 
 * @param target 
 * @param len 
 * @return path_t* 
 */
extern path_t * planner_trace_parents(int *parents, int start, int target, size_t len);

/**
 * @brief Display the path
 * 
 * @param path 
 */
extern void planner_trace(path_t *path, grid_point_t max);

extern void planner_free(path_t **path);
#endif

