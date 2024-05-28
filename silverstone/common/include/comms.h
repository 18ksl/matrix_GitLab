/**
 * @file comms.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to aid in the communication between the client and server
 * @version 0.1
 * @date 2024-05-25
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _COMMS_H_
#define _COMMS_H_

#include "grid.h"
#include <inttypes.h>
#include "graph.h"

extern size_t comms_packRequest(grid_t * pGrid, graph_point_t start, graph_point_t target, uint8_t **outBuffer);

extern size_t comms_packGrid(grid_t *pGrid, uint32_t **outBuffer);

extern int comms_unpackGrid(grid_t *pGrid, uint32_t *inBuffer);

extern path_t *comms_unpackResponse(uint8_t *inBuffer);

#endif
