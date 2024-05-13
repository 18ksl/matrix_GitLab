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


static inline void grid_new(grid_t *grid, grid_point_t dim){
    grid->len = dim.x * dim.y * dim.z;
    grid->array = (unsigned int*) malloc(grid->len*sizeof(int));
    grid->max = dim;
    for(int i = 0; i < grid->len; i++)
        grid->array[i] = 1;
}

static inline grid_point_t grid_point(int idx, grid_point_t max){
    grid_point_t c;
    c.z = idx/(max.x*max.y);
    idx -= (c.z*max.x*max.y);
    c.y = idx /max.x;
    c.x = idx % max.x;
    return c;
}

static inline size_t grid_idx(grid_point_t p, grid_point_t max){
    return ((size_t)((p.z*max.x*max.y) + (p.y*max.x) + p.x));
}

static inline int grid_check(grid_t *grid, grid_point_t p){
    return grid->array[grid_idx(p, grid->max)] == 1;
}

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

static inline void grid_place_cube(grid_t *grid, grid_point_t start, grid_point_t vol){
    for(int z = start.z; z < start.z + vol.z; z++){
        for(int x = start.x; x < start.x + vol.x; x++){
            for(int y = start.y; y < start.y + vol.y; y++)
                grid->array[grid_idx((grid_point_t){x, y, z}, grid->max)] = 0;
        }
    }
}

static inline void grid_free(grid_t *grid){
    if(grid->array != NULL){
        free(grid->array);
        grid->array = NULL;
    }
}


#endif

