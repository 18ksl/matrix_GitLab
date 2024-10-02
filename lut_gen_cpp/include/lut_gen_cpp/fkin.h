/**
 * @file fkin.h
 * @author Kieran Lachmansingh
 * @brief Header file to program to perform forward kinematics of Franka Emika Panda
 * @version 0.1
 * @date 2024-06-17
 *
 * @copyright Copyright (c) 2024
 *
 */

#ifndef FORWARD__KINEMATICS_H
#define FORWARD__KINEMATICS_H
#include <Eigen/Core>
#include <math.h>

using Vector7d = Eigen::Matrix<double, 7, 1>;

using namespace Eigen;

// Struct to hold a set of cartesian coordinates
typedef struct
{
    Vector3d translation;
    Vector4d rotation;
} link_t;
// TODO: change this to a ros service?
typedef struct
{
    link_t link[7];
} fkin_pose_t;

const std::array<std::array<double, 3>, 7> dh{{{0, 0, 0.333},
                                               {-M_PI_2, 0, 0},
                                               {M_PI_2, 0, 0.316},
                                               {M_PI_2, 0.0825, 0},
                                               {-M_PI_2, -0.0825, 0.384},
                                               {M_PI_2, 0, 0},
                                               {M_PI_2, 0.088, 0.107}}};

const Eigen::Vector4d R2q(const Eigen::Matrix3d &R);
fkin_pose_t FKin(const Vector7d &joint);
Matrix4d TF(const int i, double joint);

#endif