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
#include <stdint.h>
#include "util/coordinates.h"

typedef struct
{
    // Pointer to Dimensionless Array
    unsigned int *array;
    // Maximum XYZ values allowed in the array
    cartesian_t max;
    // Length of the array in (int)
    size_t len;
} grid_t;

/**
 * @brief Allocate memory for a 3D grid
 *
 * @param grid
 * @param dim Supply maximum X, Y, Z chordinates in a grid_point_t format
 */
extern grid_t *grid_new(cartesian_t dim)
{
    grid_t *grid = (grid_t*)malloc(sizeof(grid_t));
    grid->len = dim.x * dim.y * dim.z;
    grid->array = (unsigned int *)malloc(grid->len * sizeof(int));
    *(&grid->max) = *(&dim);
    for (int i = 0; i < grid->len; i++)
        grid->array[i] = 1;
    return grid;
}

/**
 * @brief Get the 3D position for a given array index point (from origin 0)
 *
 * @param idx The array index to use
 * @param max The maximum range of the array (typically array.max)
 * @returns The 3D position
 */
static inline cartesian_t grid_point(int idx, cartesian_t max)
{
    cartesian_t c;
    c.z = idx / (max.x * max.y);
    idx -= (c.z * max.x * max.y);
    c.x = idx /max.x; // Flip x and y because thats the only way it works
    c.y = idx % max.x;
    return c;
}

/**
 * @brief Get a point in 3D space with refernce to the robot base
 *
 * Assumes that the grid origin is the back bottom left of the workspace.
 * Assumes that the robot base is centered in the workspace.
 *
 * @param idx The array index to use
 * @param max The maximum range of the array (typically array.max)
 * @returns The 3D position referenced to the robot base
 */
static inline position_t grid_position(int idx, cartesian_t max)
{
    cartesian_t c = grid_point(idx, max);
    return (position_t){(float)(c.x - (max.x >> 1)), (float)(c.y - (max.y >> 1)), (float)(c.z)};
}

/**
 * @brief Get the array index position for a given 3D position
 *
 * @param p The point to index
 * @param max The maximum range of the array (typically array.max)
 * @returns An array index
 */
static inline size_t grid_idx(cartesian_t p, cartesian_t max)
{
    return ((size_t)((p.z * max.x * max.y) + (p.y * max.x) + p.x));
}

/**
 * @brief Macro to check if a grid point is valid
 * *NOTE: Does not check validity of the point*
 * @param grid Pointer to the grid to check
 * @param p Point to check
 * @returns True if the point is valid
 */
static inline int grid_check(grid_t *grid, cartesian_t p)
{
    return grid->array[grid_idx(p, grid->max)] == 1;
}

/**
 * @brief Print out the contents of a grid in Z slices
 *
 * @param grid Grid to print
 */
extern void grid_print(grid_t *grid);

/**
 * @brief Generate a fake obstacle in the grid
 *
 * @param grid
 * @param start Start point of the cube (top back left)
 * @param vol Volume of the cube
 */
extern void grid_place_cube(grid_t *grid, cartesian_t start, cartesian_t vol);

/**
 * @brief Free a grid object
 *
 * @param grid Object to free
 */
extern void grid_free(grid_t **grid)
{
    if (grid == NULL)
        return;
    if (*grid == NULL)
        return;
    if ((*grid)->array != NULL)
    {
        free((*grid)->array);
        (*grid)->array = NULL;
    }
    if (*grid != NULL)
    {
        free(*grid);
        *grid = NULL;
    }
}
/**
 * @brief Pack a grid into a uint32 buffer
 *
 * @param pGrid Grid to pack
 * @param outBuffer pointer to NULL uint32 pointer
 * @return size of packed grid (approx grid.len/32)
 */
extern size_t grid_pack(grid_t *pGrid, uint32_t **outBuffer)
{
    size_t packed_size = (pGrid->len + 31) / 32;
    *outBuffer = (uint32_t*)malloc(packed_size * sizeof(uint32_t));
    memset(*outBuffer, 0, packed_size * sizeof(uint32_t));

    for (size_t i = 0; i < pGrid->len; i++)
    {
        (*outBuffer)[i / 32] |= (uint32_t)((pGrid->array[i] > 0) << (i % 32));
    }
    return packed_size;
}

/**
 * @brief Unpack a grid from a uint32 buffer
 * @required pGrid != NULL, pGrid->len is set correctly
 * @param pGrid Pointer to grid to place data in
 * @param inBuffer Packed grid
 * @return pGrid->len
 */
extern int grid_unpack(grid_t *pGrid, uint32_t *inBuffer)
{
    for (size_t i = 0; i < pGrid->len; i++)
    {
        pGrid->array[i] = ((inBuffer[i / 32] & (1U << (i % 32))) > 0);
    }
    return pGrid->len;
}

#endif
