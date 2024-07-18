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

// Struct to hold a set of cartesian coordinates
typedef struct {
    int x, y, z;
} cartesian_t;

// Struct to hold a quaternion orientation
typedef struct {
    float x, y, z, w;
} quaternion_t;

// Struct to hold a robot pose
typedef struct {
    cartesian_t location;
    quaternion_t orientation;
    int elbow_orientation;
} pose_t;

#endif
