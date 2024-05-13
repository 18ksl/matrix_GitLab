#ifndef _MAIN_H_
#define _MAIN_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>
#include "csr.h"
#include "grid.h"
// #include <mpi/mpi.h>


// Returns the number of Verticies added
extern int conv_pos_csr(grid_t *grid, CSR_t *graph);

extern int *dijkstra(CSR_t *graph, int start_idx);

#endif
