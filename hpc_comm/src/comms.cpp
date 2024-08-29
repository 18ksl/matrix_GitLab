/**
 * @file comms.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to aid in the communication between the client and server
 * @version 0.2
 * @date 2024-06-05
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "comms.hpp"
#include "util/definitions.h"
#include <iostream>
#include <string>
// #include "narval.pb.h"

extern "C"{
#include "grid.h"
}

using namespace std;

size_t comms_packRequest(
        grid_t * pGrid,
        cartesian_t start, cartesian_t target,
        quaternion_t orientation, int elbow_orientation,
        uint8_t **outBuffer)
{

    search_request request = search_request();

    // pack the grid into the message
    uint32_t *packed_grid = NULL;
    size_t n_packed_grid = grid_pack(pGrid, &packed_grid);
    request.mutable_grid_data()->Assign(packed_grid, packed_grid + n_packed_grid);
    
    // Set basics
    request.set_start_x(start.x);
    request.set_start_y(start.y);
    request.set_start_z(start.z);

    request.set_target_x(target.x);
    request.set_target_y(target.y);
    request.set_target_z(target.z);

    request.set_orientation_x(orientation.x);
    request.set_orientation_y(orientation.y);
    request.set_orientation_z(orientation.z);
    request.set_orientation_w(orientation.w);

    request.set_elbow_orientation(elbow_orientation);

    // Pack the message into a buffer
        
    size_t out_size = request.ByteSizeLong();
    (*outBuffer) = (uint8_t*)malloc(out_size);

    request.SerializeToArray((*outBuffer), out_size);

    return out_size;
}


size_t comms_initConnection( grid_t *pGrid, uint8_t **outBuffer){
    buffer_update init = buffer_update();
    init.set_grid_length(pGrid->len);
    init.set_grid_max_x(pGrid->max.x);
    init.set_grid_max_y(pGrid->max.y);
    init.set_grid_max_z(pGrid->max.z);

    // Pack the message into a buffer
        
    size_t out_size = init.ByteSizeLong();
    (*outBuffer) = (uint8_t*)malloc(out_size);

    init.SerializeToArray((*outBuffer), out_size);

    return out_size;
}

