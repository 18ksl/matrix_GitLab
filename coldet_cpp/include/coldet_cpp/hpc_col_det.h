/**
 * @file hpc_col_det.h
 * @author Kieran Lachmansingh
 * @brief header file for collision detection on supercomputers
 * @version 0.1
 * @date 2024-06-25
 *
 * @copyright Copyright (c) 2024
 *
 */

#ifndef _HPC_COL_DET_H_
#define _HPC_COL_DET_H_

// Struct to hold a set of cartesian coordinates
typedef struct
{
    int x, y, z;
} vector3_t;

// Struct to hold a quaternion orientation
typedef struct
{
    int x, y, z, w;
} quaternion_t;


#endif