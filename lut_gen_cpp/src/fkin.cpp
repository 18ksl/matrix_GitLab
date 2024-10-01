/**
 * @file fkin.cpp
 * @author Kieran Lachmansingh
 * @brief Program to perform forward kinematics of Franka Emika Panda
 * @version 0.1
 * @date 2024-06-17
 *
 * @copyright Copyright (c) 2024
 *
 */

#include "lut_gen_cpp/fkin.h"

using namespace Eigen;

fkin_pose_t FKin(const Vector7d &joint)
{
    fkin_pose_t result;

    Matrix4d T;
    T = Matrix4d::Identity();
    for (int i = 0; i < 7; i++)
    {
        T = T * TF(i, joint(i));
        result.link[i].translation = T.block(0, 3, 3, 1);
        result.link[i].rotation = T.block(0, 0, 3, 3);
    }
    return result;
}
Matrix4d TF(const int i, double joint)
{
    Matrix4d TF;
    double alpha, a, d, q;
    alpha = dh[i][0];
    a = dh[i][1];
    d = dh[i][2];
    q = joint;

    TF << (cos(q), -sin(q), 0, a,
           sin(q) * cos(alpha), cos(q) * cos(alpha), -sin(alpha), -sin(alpha) * d,
           sin(q) * sin(alpha), cos(q) * sin(alpha), cos(alpha), cos(alpha) * d,
           0, 0, 0, 1);
    return TF;
}