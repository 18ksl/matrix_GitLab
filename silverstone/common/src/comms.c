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
#include "benchmark.h"
#include "narval.pb-c.h"

extern size_t comms_packRequest(grid_t * pGrid,uint32_t start, uint32_t end, uint8_t **outBuffer){
    SearchRequest *req = malloc(sizeof(SearchRequest));
    search_request__init(req);
    req->start_point = start;
    req->end_point = end;
    req->timestamp = UTCTimeMS();
    req->n_grid_data = comms_packGrid(pGrid, &req->grid_data);
    req->grid_length = pGrid->len;

    req->grid_max_x = (uint32_t)pGrid->max.x;
    req->grid_max_y = (uint32_t)pGrid->max.y;
    req->grid_max_z = (uint32_t)pGrid->max.z;
    req->has_grid_max_x = 1;
    req->has_grid_max_y = 1;
    req->has_grid_max_z = 1;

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


grid_t *comms_unpackGrid(uint32_t *inBuffer, size_t buf_len, uint32_t grid_len){
    grid_t *pGrid = malloc(sizeof(grid_t));
    pGrid->len = grid_len;
    pGrid->array = malloc(pGrid->len*sizeof(uint32_t));
    for(size_t i = 0; i < pGrid->len; i++){
        pGrid->array[i] = ((inBuffer[i/32] & (1U << (i % 32))) > 0);
    }
    return pGrid;
}

uint8_t *comms_packResponse(path_t *pPath){
    return NULL;
}

path_t *comms_unpackResponse(uint8_t *inBuffer){
    return NULL;
}


