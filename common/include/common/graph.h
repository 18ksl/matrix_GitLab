/**
 * @file graph.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Common definitions for all graph_ files
 * @version 0.1
 * @date 2024-05-27
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _GRAPH_H_
#define _GRAPH_H_

#include "grid.h"
#include "util/definitions.h"
#include "util/coordinates.h"
#include "csr.h"

typedef struct {
    CSR_t *pCSR;
    cartesian_t grid_max;
    int n_elbow_positions;
} graph_t;

typedef struct {
    size_t len;
    pose_t points[BUFFER_SIZE];
} path_t;

#endif
