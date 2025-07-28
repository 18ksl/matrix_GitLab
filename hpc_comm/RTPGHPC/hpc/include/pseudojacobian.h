/**
 * @file pseudojacobian.h
 * @author Vinay Chawda (vinay.chawda@disneyresearch.com)
 * edited by Kieran Lachmansingh for use in RTPGHPC
 * @brief Optimized Pseudo-Jacobian solver header
 * @details Contains SIMD-optimized data structures and function declarations
 *          for robot kinematics calculations using AVX/SSE instructions
 * @version 3.0
 * @date 2025-05-01
 *
 * @copyright Copyright (c) 2025
 */

#ifndef _PSEUDOJACOBIAN_H_
#define _PSEUDOJACOBIAN_H_

//#include <stdio.h>
//#include <lapacke.h>
//#include <cblas.h>
//#include <math.h>
//#include "libcomm/util/linalg.h"
//#include "stdbool.h"
//#include <memory.h>
//
//#define _USE_MATH_DEFINES
//
//
//
//#include "kinematics.h"
//
//// Basic constants
//#define EPSILON 1e-6
//#define N_JOINTS 7
//#define N_STEPS 20
//#define CONVERGENCE_THRESHOLD 1e-6
//// Nullspace configuration gain for secondary task optimization
//#define NULL_SPACE_CF_GAIN() (5000)
//
//// Add these safety checks at the top
//#define CHECK_ARRAY_BOUNDS(index, size)                                              \
//    do                                                                               \
//    {                                                                                \
//        if ((index) < 0 || (index) >= (size))                                        \
//        {                                                                            \
//            printf("ERROR: Array index %d out of bounds (size: %d)\n", index, size); \
//            return false;                                                            \
//        }                                                                            \
//    } while (0)
//
//// DH parameters for robot kinematics
//static const double dhparams[N_JOINTS][4] = {
//    {0.0, 33.3, -M_PI_2, 0.0},         // Joint 1: [a, d, alpha, theta]
//    {0.0, 0.0, M_PI_2, 0.0},       // Joint 2
//    {8.25, 31.6, M_PI_2, 0.0},      // Joint 3
//    {-8.25, 0.0, -M_PI_2, 0.0},     // Joint 4
//    {0.0, 38.4, M_PI_2, 0.0}, // Joint 5
//    {8.8, 0.0, M_PI_2, 0.0},        // Joint 6
//    {0.0, 0.0, 0.0, 0.0}       // Joint 7
//
//};
//
//// Joint limits
//static const struct
//{
//    double min[7];
//    double max[7];
//    double center[7];
//} limits = {
//    .min = {-2.7524, -1.6747, -2.7524, -2.9182, -2.7524, -0.0166, -2.7524},
//    .max = {2.7524, 1.6747, 2.7524, -0.0663, 2.7524, 3.5649, 2.7524},
//    .center = {0.0, 0.0, 0.0, -1.5708, 0.0, 1.8675, 0.0}};
//
//// Base transform
//static const Matrix4d TBase = {
//    .data = {
//        {1, 0, 0, 0},
//        {0, 1, 0, 0},
//        {0, 0, 1, 0},
//        {0, 0, 0, 1}}};
//
//static const Matrix4d TTool = {
//    .data = {
//        {1, 0, 0, 0},
//        {0, 1, 0, 0},
//        {0, 0, 1, 0.107},
//        {0, 0, 0, 1}}};
//
//// Function declarations
//static inline void svd(double A[6][N_JOINTS], int m, int n,
//         double U[6][6],
//         double S[6],
//         double V[N_JOINTS][N_JOINTS]);
//
//static void pseudo_inverse(double J[6][N_JOINTS], int m, int n, double Jinv[N_JOINTS][6]);
//
//static inline void nullspace_cost(double *q);
//
//bool pseudo_jacobian(struct kinsolution *soln,
//                     const Matrix4d *TDes,
//                     const double xdot[6],
//                     const double q_start[7]);
//
//static inline void print_matrix4d(const char *name, const Matrix4d *M);
//
//static inline void print_jacobian(const char *name, double J[6][N_JOINTS]);
//
//static inline void invert_transform(const Matrix4d *T, Matrix4d *Tinv);
//
//static inline void matrix4d_mult(const Matrix4d *A, const Matrix4d *B, Matrix4d *C);
//
//static inline void vec3_mat4_mult(const vector_t v, const Matrix4d *T, vector_t *_new);
//
//static void fkin(Matrix4d *T, const double q[N_JOINTS], double J[6][N_JOINTS], struct kinsolution *soln);
//
//extern void fkin_to6(double* R6[3][3], const double q[N_JOINTS-1]);
//
//static inline void print_matrix(const char *label, const double mat[3][3]);
//
//static inline void print_vector(const char *label, const double vec[3]);
//
//static inline void Rerr(const Matrix4d *R1, const Matrix4d *R2, double e[3]);
//
//static inline void Terr(const Matrix4d *T1, const Matrix4d *T2, double delta_x[6]);
//
///**
// * @brief Forward kinematics check function based on DH parameters
// * 
// * @param joints The joint angles
// * @param position Output position vector
// * @param rotation Output rotation matrix (can be NULL if not needed)
// */
//void fkin_check(const double joints[N_JOINTS], vector_t *position, double rotation[3][3]);

#endif // _PSEUDOJACOBIAN_H_
