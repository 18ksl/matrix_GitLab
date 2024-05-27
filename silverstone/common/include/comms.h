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
#include "path.h"
#include <inttypes.h>

extern size_t comms_packRequest(grid_t * pGrid,uint32_t start, uint32_t end, uint8_t **outBuffer);

extern size_t comms_packGrid(grid_t *pGrid, uint32_t **outBuffer);

extern grid_t *comms_unpackGrid(uint32_t *inBuffer, size_t buf_len, uint32_t grid_len);

extern uint8_t *comms_packResponse(path_t *pPath);

extern path_t *comms_unpackResponse(uint8_t *inBuffer);

#endif
