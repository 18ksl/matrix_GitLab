/**
 * @file graph_generator.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Path Planner Algorithm
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _GRAPH_GENERATOR_H_
#define _GRAPH_GENERATOR_H_

#include "graph.h"

/**
 * @brief Generate a sparse row graph from a 3D grid
 *
 * @param pGrid 
 * @param pGraph 
 * @return 
 */
extern int graph_generate(grid_t *pGrid, graph_t **pGraph, grid_point_t orientation);


#endif
