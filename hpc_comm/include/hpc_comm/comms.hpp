/**
 * @file comms.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to aid in the communication between the client and server
 * @version 0.2
 * @date 2024-06-05
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _COMMS_H_
#define _COMMS_H_

extern "C"{
#include "grid.h"
}
#include <inttypes.h>

extern size_t comms_packRequest(
        grid_t * pGrid,
        cartesian_t start, cartesian_t target,
        quaternion_t orientation, int elbow_orientation,
        uint8_t **outBuffer);

extern size_t comms_initConnection(
        grid_t *pGrid,
        uint8_t **outBuffer
        );

#endif
