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

#include "fkin.h"

#define PI 3.14

using namespace Eigen;

int FKin(const Vector7f &joint)
{
    const MatrixDHf dh;
    dh << 0, 0, 0.333, joint(0),
        -PI / 2, 0, 0, joint(1),
        PI / 2, 0, 0.316, joint(2),
        PI / 2, 0.0825, 0, joint(3),
        -PI / 2, -0.0825, 0.384, joint(4),
        PI / 2, 0, 0, joint(5),
        PI / 2, 0.088, 0.107, joint(6);

    T_01=TF(0,dh);
    T_12=TF(0,dh);
    T_23=TF(0,dh);
    T_34=TF(0,dh);
    T_45=TF(0,dh);
    T_56=TF(0,dh);
    T_67=TF(0,dh);

    
}
Matrix4f TF(const int i, const MatrixDHf &dh)
{
    alpha = dh(i, 0);
    a = dh(i, 1);
    d = dh(i, 2);
    q = dh(i, 3);

    Matrix4f TF << (cos(q), -sin(q), 0, a,
                    sin(q) * cos(alpha), cos(q) * cos(alpha), -sin(alpha), -sin(alpha) * d,
                    sin(q) * sin(alpha), cos(q) * sin(alpha), cos(alpha), cos(alpha) * d,
                    0, 0, 0, 1);
    return TF;
}