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
#include <iostream>

using namespace Eigen;
const Eigen::Vector4d R2q(const Eigen::Matrix3d &R)
{
    float w, x, y, z;

    w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<double>(0)));
    x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<double>(0)));
    y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<double>(0)));
    z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<double>(0)));

    if (R(2, 1) < R(1, 2))
        x = -x;
    if (R(0, 2) < R(2, 0))
        y = -y;
    if (R(1, 0) < R(0, 1))
        z = -z;

    Eigen::Vector4d q;
    q << x, y, z, w;
    return q;
}
fkin_pose_t FKin(const Vector7d &joint)
{
    fkin_pose_t result;

    Matrix4d T;
    T = Matrix4d::Identity();
    for (int i = 0; i < 7; i++)
    {
        T = T * TF(i, joint(i));
        result.link[i].translation = T.block(0, 3, 3, 1);
        result.link[i].rotation = R2q(T.block(0, 0, 3, 3));
    }
    return result;
}
Matrix4d TF(const int i, double joint)
{
    // std::cout << "TF" << std::to_string(i) << "\n";
    double alpha, a, d, q;
    alpha = dh[i][0];
    a = dh[i][1];
    d = dh[i][2];
    q = joint;
    // std::cout << "Joint" << std::to_string(i) << "is :" << std::to_string(joint)<< "\n";

    Matrix4d TF{
        {cos(q), -sin(q) * cos(alpha), sin(q) * sin(alpha), a * cos(q)},
        {sin(q), cos(q) * cos(alpha), -cos(q) * sin(alpha), a * sin(q)},
        {0, sin(alpha), cos(alpha), d},
        {0, 0, 0, 1}};
    return TF;
}