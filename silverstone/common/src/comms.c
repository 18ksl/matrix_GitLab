/**
 * @file comms.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Functions to aid in the communication between the client and server
 * @version 0.1
 * @date 2024-05-25
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#include "comms.h"
#include "narval.pb-c.h"

size_t comms_packRequest(grid_t * pGrid, graph_point_t start, graph_point_t target, uint8_t **outBuffer){
    SearchRequest *req = malloc(sizeof(SearchRequest));
    search_request__init(req);
    req->n_grid_data = comms_packGrid(pGrid, &req->grid_data);

    req->start_x = start.grid_location.x;
    req->start_y = start.grid_location.y;
    req->start_z = start.grid_location.z;

    req->target_x = target.grid_location.x;
    req->target_y = target.grid_location.y;
    req->target_z = target.grid_location.z;

    // IDK robots orientation scheme
    req->roll = target.grid_orientation.x;
    req->pitch = target.grid_orientation.y;
    req->yaw = target.grid_orientation.z;

    req->elbow_position = start.elbow_location;

    size_t size = search_request__get_packed_size(req);
    (*outBuffer) = malloc(size);
    search_request__pack(req, *outBuffer);
    return size;
}


size_t comms_packGrid(grid_t *pGrid, uint32_t **outBuffer){
    size_t packed_size = (pGrid->len+31)/32;
    *outBuffer = malloc(packed_size*sizeof(uint32_t));
    memset(*outBuffer, 0, packed_size*sizeof(uint32_t));

    for(size_t i = 0; i < pGrid->len; i++){
        (*outBuffer)[i/32] |= (uint32_t)((pGrid->array[i] > 0) << (i % 32));
    }
    return packed_size;
}


int comms_unpackGrid(grid_t *pGrid, uint32_t *inBuffer){
    for(size_t i = 0; i < pGrid->len; i++){
        pGrid->array[i] = ((inBuffer[i/32] & (1U << (i % 32))) > 0);
    }
    return pGrid->len;
}

uint8_t *comms_packResponse(path_t *pPath){
    return NULL;
}

path_t *comms_unpackResponse(uint8_t *inBuffer){
    return NULL;
}


