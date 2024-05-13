#ifndef _MAIN_H_
#define _MAIN_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>
#include "csr.h"
#include "grid.h"
// #include <mpi/mpi.h>


/**
 * @brief Convert a 3D grid into a CSR Graph
 *
 * @param grid Grid to convert
 * @param graph Initialized CSR Graph
 * @return The number of Verticies added
 */
extern int conv_pos_csr(grid_t *grid, CSR_t *graph);

/**
 * @brief Dijkstra's Algorithm:
 *
 * @param graph Graph to search
 * @param start_idx Node to start the search at 
 * @return Array containing the parent node for any given node
 */
extern int *dijkstra(CSR_t *graph, int start_idx);

#endif
