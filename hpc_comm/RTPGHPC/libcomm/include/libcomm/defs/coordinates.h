/**
 * @file coordinates.h
 * @author Jacob Chisholm (https://Jchisholm204.github.io)
 * @brief 
 * @version 0.1
 * @date 2024-05-14
 * 
 * @copyright Copyright (c) 2024
 * 
 */

#ifndef _COORDINATES_H_
#define _COORDINATES_H_
#include <inttypes.h>

// Struct to hold a set of cartesian coordinates
typedef struct {
    int x, y, z;
} cartesian_t;

// Struct to hold an exact position in 3D space
typedef struct {
    double x, y, z;
} vector_t;

typedef struct {
    vector_t x_prime;
    vector_t y_prime;
    vector_t z_prime;
} matrix_t;

// Struct to hold a quaternion orientation
typedef struct {
    double x, y, z, w;
} quaternion_t;

typedef struct rpose_t {
    double joints[7];
    uint8_t elbow_shift;
    vector_t position;
} rpose_t;

#endif
