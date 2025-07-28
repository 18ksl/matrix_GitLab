/**
 * @file grid.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * NOTE: This file also uses bit shifts during conversion to specify elbow positions
 * Use << when converting from robot position to grid index
 * Use >> when converting from grid index to robot position
 * @copyright Copyright (c) 2024
 * 
 * GRID INDEXING SYSTEM EXPLANATION:
 * 
 * This system uses a combined indexing approach that encodes both spatial position
 * and robot configuration (elbow position) into a single index.
 * 
 * 1. BASIC SPATIAL INDEXING:
 *    - The 3D workspace is represented as a grid with dimensions (max.x, max.y, max.z)
 *    - Each point has integer coordinates (x,y,z) relative to grid origin (back bottom left)
 *    - Linear index calculation: index = (z*max.x*max.y) + (y*max.x) + x
 * 
 * 2. ROBOT-RELATIVE COORDINATES:
 *    - Grid origin: back bottom left of workspace
 *    - Robot base: centered in workspace (x,y plane)
 *    - Conversion: robot_pos = grid_pos - (max/2) for x,y coordinates
 * 
 * 3. COMBINED INDEX WITH ELBOW POSITIONS:
 *    - Format: [Spatial Index Bits | Elbow Position Bits]
 *    - lg_elbow_positions = log2(number of elbow positions)
 *    - Creating combined index: (spatial_index << lg_elbow_positions) | elbow_position
 *    - Extracting spatial index: combined_index >> lg_elbow_positions
 *    - Extracting elbow position: combined_index & (variations - 1)
 * 
 * 4. BIT SHIFT USAGE:
 *    - Use << when converting from robot position to grid index (adding elbow position)
 *    - Use >> when converting from grid index to robot position (removing elbow position)
 * 
 * Example:
 * - With 8 elbow positions (lg_elbow_positions = 3):
 * - Spatial index 42, Elbow position 5
 * - Combined index = (42 << 3) | 5 = 341
 * - To extract: 341 >> 3 = 42 (spatial), 341 & 7 = 5 (elbow)
 */
#ifndef _GRID_H_
#define _GRID_H_

#include <stdlib.h>
#include <stddef.h>
#include <malloc.h>
#include <memory.h>
#include <stdint.h>
#include <math.h>
#include "libcomm/defs/coordinates.h"

typedef struct {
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
extern grid_t * grid_new(cartesian_t dim);

/**
 * @brief Convert linear index to 3D grid coordinates
 * (Previously: grid_point)
 *
 * @param idx The array index to convert
 * @param max The maximum range of the array (typically array.max)
 * @return The 3D grid coordinates relative to grid origin (back bottom left)
 */
static inline cartesian_t grid_index_to_coordinates(int idx, cartesian_t max){
    cartesian_t c;
    c.z = idx/(max.x*max.y);
    idx -= (c.z*max.x*max.y);
    c.y = idx /max.x; 
    c.x = idx % max.x;
    return c;
}

/**
 * @brief Convert linear index to robot-relative 3D position
 * (Previously: grid_position)
 * 
 * @param idx The array index to convert
 * @param max The maximum range of the array (typically array.max)
 * @return The 3D position referenced to the robot base
 */
static inline vector_t grid_index_to_robot_position(int idx, cartesian_t max){
    cartesian_t c = grid_index_to_coordinates(idx, max);
    return (vector_t){(double)(c.x - (max.x >> 1)), (double)(c.y - (max.y >> 1)), (double)(c.z)};
}

/**
 * @brief Convert robot-relative position to grid coordinates
 * (Previously: grid_revert)
 *
 * @param vec Robot-relative position vector
 * @param max The maximum range of the array (typically array.max)
 * @return Grid coordinates relative to grid origin
 */
static inline cartesian_t grid_robot_position_to_coordinates(vector_t vec, cartesian_t max){
    if(vec.x>=max.x>>1){
        fprintf(stderr, "X coordinate out of bounds: %0.1f\n", vec.x);
        abort();
    }
    if(vec.y>=max.y>>1){
        fprintf(stderr, "Y coordinate out of bounds: %0.1f\n", vec.y);
        abort();
    }
    vec.x += (max.x >> 1);
    vec.y += (max.y >> 1);
    // vec.z += (max.z >> 1);
    return (cartesian_t){(int)round(vec.x), (int)round(vec.y), (int)round(vec.z)};
}

/**
 * @brief Convert 3D grid coordinates to linear index
 * (Previously: grid_idx)
 * 
 * @param p The grid coordinates to convert
 * @param max The maximum range of the array (typically array.max)
 * @return The corresponding linear index
 */
static inline size_t grid_coordinates_to_index(cartesian_t p, cartesian_t max){
    return ((size_t)((p.z*max.x*max.y) + (p.y*max.x) + p.x));
}

/**
 * @brief Convert robot-relative position to linear index
 * (Previously: grid_vidx)
 * 
 * @param vec The robot-relative position to convert
 * @param max The maximum range of the array (typically array.max)
 * @return The corresponding linear index
 */
static inline size_t grid_robot_position_to_index(vector_t vec, cartesian_t max){
    return grid_coordinates_to_index(grid_robot_position_to_coordinates(vec, max), max);
}

/**
 * @brief Check if a grid point is marked as valid
 * (Previously: grid_check)
 *
 * @param grid Pointer to the grid to check
 * @param p Point to check
 * @return True if the point is valid 
 */
static inline int grid_is_valid(grid_t *grid, cartesian_t p){
    return grid->array[grid_coordinates_to_index(p, grid->max)] == 1;
}

/**
 * @brief Extract robot-relative position from combined index with elbow position
 * (Previously: grid_review)
 *
 * @param idx The combined index (spatial index + elbow position)
 * @param max The maximum range of the array (typically array.max)
 * @param elbow_positions The number of elbow positions (log2 value)
 * @return The robot-relative position
 */
static inline vector_t grid_combined_index_to_robot_position(int idx, cartesian_t max, int elbow_positions){
    return grid_index_to_robot_position(idx >> elbow_positions, max);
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
extern void grid_free(grid_t **grid);
/**
 * @brief Pack a grid into a uint32 buffer
 *
 * @param pGrid Grid to pack
 * @param outBuffer pointer to NULL uint32 pointer
 * @return size of packed grid (approx grid.len/32)
 */
extern size_t grid_pack(grid_t *pGrid, uint32_t **outBuffer);


/**
 * @brief Unpack a grid from a uint32 buffer
 * @required pGrid != NULL, pGrid->len is set correctly
 * @param pGrid Pointer to grid to place data in
 * @param inBuffer Packed grid
 * @return pGrid->len
 */
extern int grid_unpack(grid_t *pGrid, uint32_t *inBuffer);

#endif

