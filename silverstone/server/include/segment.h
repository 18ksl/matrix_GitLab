/**
 * @file segment.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to segment and recombine the grid
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _SEGMENT_H_
#define _SEGMENT_H_
#include "grid.h"
#include "graph.h"

/**
 * @brief Use MPI to segment the grid into z segments
 *
 * @param pGrid The Entire grid
 * @return a grid segment that can be processed in a thread
 */
extern grid_t *segment(grid_t *pGrid, int proc_id, int n_procs, int *z_segments);

/**
 * @brief Recompile a segmented graph into a complete graph
 *
 * @param pGraph The threads grid segment
 * @return The complete graph
 */
extern graph_t *unsegment(graph_t *pGraph, int procID, int n_procs, int z_segments);


#endif
