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
 * @brief Generate a path from the parents array
 * 
 * @param parents 
 * @param start 
 * @param target 
 * @param len 
 * @return path_t* 
 */
extern path_t * path_trace_parents(int *parents, int start, int target, size_t len);

/**
 * @brief Display the path
 * 
 * @param path 
 */
extern void path_trace(path_t *path, grid_point_t max);

extern void path_free(path_t **path);
#endif

