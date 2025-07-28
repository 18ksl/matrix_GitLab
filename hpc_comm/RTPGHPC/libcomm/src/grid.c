/**
 * @file grid.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief Grid utilities for 3D workspace representation and manipulation
 * @version 0.2
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#include "libcomm/structs/grid.h"

grid_t * grid_new(cartesian_t dim){
    grid_t * grid = malloc(sizeof(grid_t));
    grid->len = dim.x * dim.y * dim.z;
    grid->array = (unsigned int*) malloc(grid->len*sizeof(int));
    *(&grid->max) = *(&dim);
    for(int i = 0; i < grid->len; i++)
        grid->array[i] = 1;
    return grid;
}

void grid_print(grid_t *grid){
    for(int z = 0; z < grid->max.z; z++){
        printf("Z: %d", z);
        for(int i = 0; i < grid->max.x; i++) printf(" %d ", i);
        printf("\n");
        for(int y = 0; y < grid->max.y; y++){
            printf("Y%d: ", y);
            for(int x = 0; x < grid->max.x; x++){
                printf(" %d ", grid->array[grid_coordinates_to_index(((cartesian_t){x, y, z}), grid->max)]);
            }
            printf("\n");
        }
        printf("\n");
    }
}

void grid_place_cube(grid_t *grid, cartesian_t start, cartesian_t vol){
    for(int z = start.z; z < start.z + vol.z; z++){
        for(int x = start.x; x < start.x + vol.x; x++){
            for(int y = start.y; y < start.y + vol.y; y++)
                grid->array[grid_coordinates_to_index((cartesian_t){x, y, z}, grid->max)] = 0;
        }
    }
}

void grid_free(grid_t **grid){
    if(grid == NULL) return;
    if(*grid == NULL) return;
    if((*grid)->array != NULL){
        free((*grid)->array);
        (*grid)->array = NULL;
    }
    if(*grid != NULL){
        free(*grid);
        *grid = NULL;
    }
}

size_t grid_pack(grid_t *pGrid, uint32_t **outBuffer){
    size_t packed_size = (pGrid->len+31)/32;
    *outBuffer = malloc(packed_size*sizeof(uint32_t));
    memset(*outBuffer, 0, packed_size*sizeof(uint32_t));

    for(size_t i = 0; i < pGrid->len; i++){
        (*outBuffer)[i/32] |= (uint32_t)((pGrid->array[i] > 0) << (i % 32));
    }
    return packed_size;
}


int grid_unpack(grid_t *pGrid, uint32_t *inBuffer){
    for(size_t i = 0; i < pGrid->len; i++){
        pGrid->array[i] = ((inBuffer[i/32] & (1U << (i % 32))) > 0);
    }
    return pGrid->len;
}

