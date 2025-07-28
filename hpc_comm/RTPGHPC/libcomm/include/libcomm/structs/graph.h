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
#include "libcomm/defs/definitions.h"
#include "libcomm/defs/coordinates.h"
#include "libcomm/structs/pcsr.h"

typedef struct {
    pcsr_t *pCSR;
    cartesian_t grid_max;
    int n_elbow_positions;
    int lg_elbow_positions;
} graph_t;

#endif
