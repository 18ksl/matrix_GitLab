/**
 * @file grid.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.2
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#include "grid.h"

void grid_print(grid_t *grid){
    for(int z = 0; z < grid->max.z; z++){
        printf("Z: %d", z);
        for(int i = 0; i < grid->max.x; i++) printf(" %d ", i);
        printf("\n");
        for(int y = 0; y < grid->max.y; y++){
            printf("Y%d: ", y);
            for(int x = 0; x < grid->max.x; x++){
                printf(" %d ", grid->array[grid_idx(((cartesian_t){x, y, z}), grid->max)]);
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
                grid->array[grid_idx((cartesian_t){x, y, z}, grid->max)] = 0;
        }
    }
}


