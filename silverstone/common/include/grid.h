/**
 * @file grid.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */
#ifndef _GRID_H_
#define _GRID_H_

#include <stddef.h>
#include <malloc.h>
#include <memory.h>

typedef struct {
    int x, y, z;
} grid_point_t;


typedef struct {
    // Pointer to Dimensionless Array
    unsigned int *array;
    // Maximum XYZ values allowed in the array
    grid_point_t max;
    // Length of the array in (int)
    size_t len;
} grid_t;


/**
 * @brief Allocate memory for a 3D grid
 *
 * @param grid 
 * @param dim Supply maximum X, Y, Z chordinates in a grid_point_t format
 */
static inline grid_t * grid_new(grid_point_t dim){
    grid_t * grid = malloc(sizeof(grid_t));
    grid->len = dim.x * dim.y * dim.z;
    grid->array = (unsigned int*) malloc(grid->len*sizeof(int));
    *(&grid->max) = *(&dim);
    for(int i = 0; i < grid->len; i++)
        grid->array[i] = 1;
    return grid;
}

/**
 * @brief Get the 3D position for a given array index point
 *
 * @param idx The array index to use
 * @param max The maximum range of the array (typically array.max)
 * @returns The 3D position
 */
static inline grid_point_t grid_point(int idx, grid_point_t max){
    grid_point_t c;
    c.z = idx/(max.x*max.y);
    idx -= (c.z*max.x*max.y);
    c.y = idx /max.x;
    c.x = idx % max.x;
    return c;
}

/**
 * @brief Get the array index position for a given 3D position
 *
 * @param p The point to index
 * @param max The maximum range of the array (typically array.max)
 * @returns An array index
 */
static inline size_t grid_idx(grid_point_t p, grid_point_t max){
    return ((size_t)((p.z*max.x*max.y) + (p.y*max.x) + p.x));
}

/**
 * @brief Macro to check if a grid point is valid
 * *NOTE: Does not check validity of the point*
 * @param grid Pointer to the grid to check
 * @param p Point to check
 * @returns True if the point is valid 
 */
static inline int grid_check(grid_t *grid, grid_point_t p){
    return grid->array[grid_idx(p, grid->max)] == 1;
}

/**
 * @brief Print out the contents of a grid in Z slices
 *
 * @param grid Grid to print
 */
static inline void grid_print(grid_t *grid){
    for(int z = 0; z < grid->max.z; z++){
        printf("Z: %d", z);
        for(int i = 0; i < grid->max.x; i++) printf(" %d ", i);
        printf("\n");
        for(int y = 0; y < grid->max.y; y++){
            printf("Y%d: ", y);
            for(int x = 0; x < grid->max.x; x++){
                printf(" %d ", grid->array[grid_idx(((grid_point_t){x, y, z}), grid->max)]);
            }
            printf("\n");
        }
        printf("\n");
    }
}

/**
 * @brief Generate a fake obstacle in the grid
 *
 * @param grid 
 * @param start Start point of the cube (top back left)
 * @param vol Volume of the cube
 */
static inline void grid_place_cube(grid_t *grid, grid_point_t start, grid_point_t vol){
    for(int z = start.z; z < start.z + vol.z; z++){
        for(int x = start.x; x < start.x + vol.x; x++){
            for(int y = start.y; y < start.y + vol.y; y++)
                grid->array[grid_idx((grid_point_t){x, y, z}, grid->max)] = 0;
        }
    }
}

/**
 * @brief Free a grid object
 *
 * @param grid Object to free
 */
static inline void grid_free(grid_t **grid){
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


#endif

