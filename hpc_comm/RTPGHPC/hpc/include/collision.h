/**
 * @file collision.h
 * @author 
 * @brief HPC Collision detection for the Kuka Panda
 * @version 0.1
 * @date 2024-06-24
 * 
 * @copyright Copyright (c) 2024
 *
 */

#ifndef _COLLISION_H_
#define _COLLISION_H_

// #include "kinematics.h"
// #include "pathgen.h"
// #include "libcomm/util/linalg.h"
// #include "libcomm/defs/definitions.h"
// #include "libcomm/structs/stack.h"
#include "analytic_ikin.h"



// //#define DEBUG
#define RADIUS 8

struct limits {
    vector_t max;
    vector_t min;
};

struct pose {
    // Array of invalid grid points
    vector_t *invalid_points;
    size_t      n_invalid_points;
    // Array of gimbal locations
    vector_t splines[N_GIMBALS];
    // Gimbal locations mapped to origin
    vector_t axis_splines[N_GIMBALS];
    // Operators for the robot arm
    mat3x3_t   operators[N_GIMBALS];
    // Bounds of the arm
    struct limits major_limits,
                  minor_limits[N_GIMBALS];
};

unsigned int inArm(struct pose *pPose);

#endif

