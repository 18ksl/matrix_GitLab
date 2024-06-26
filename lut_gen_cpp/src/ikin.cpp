/**
 * @file ikin.cpp
 * @author Kieran Lachmansingh
 * @brief Sample program to perform inverse kinematics of Franka Emika Panda given a wrist angle
 * @version 0.1
 * @date 2024-06-17
 *
 * @copyright Copyright (c) 2024
 *
 */

using namespace Eigen;
using namespace std;
int check_pose(grid_t *pGrid, pose_t pose)
{
    // Create panda object
    PandaKinematics panda;

    // 6D vector to hold end effector x,y,z and axis angle representation
    Vec6d EE_pose;

    //  Vector of unknown size to store joint angle solution
    VecXd qout;

    // Convert quaternion to euler angles
    Vector3f rot;
    rot = getAngles(q2R(pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w));

    // Set desired pose of EE
    EE_pose << pose.location.x, pose.location.y, pose.location.z,
        rot(0), rot(1), rot(2); // x,y,z: [m] | x,y,z [rad]

    // Set printing format to display results to screen
    Eigen::IOFormat format(-1, 0, " ", "\n", "  ");

    // Create time variable to store start time
    std::chrono::high_resolution_clock::time_point start;
    Duration duration;

    start = std::chrono::high_resolution_clock::now();
    qout = panda.xToQ(pose, a);
    duration = std::chrono::high_resolution_clock::now() - start;
    std::cout << "  Time: " << duration.count() << "sec" << std::endl;
    std::cout << "  Solution:" << std::endl;
    std::cout << qout.format(format) << std::endl;

    return FKin(qout);
}
const Eigen::Matrix3f q2R(float x, float y, float z, float w)
{
    float n2 = w * w + x * x + y * y + z * z;
    Eigen::Matrix3f R;
    Eigen::Matrix3f r;
    r << -y * y - z * z,
        x * y - w * z,
        x * z + w * y,
        x * y + w * z,
        -x * x - z * z,
        y * z - w * x,
        x * z - w * y,
        y * z + w * x,
        -x * x - y * y;
    R = Eigen::Matrix3f::Identity() + (2 / n2) * r;
    return R;
}

const Eigen::Vector3f getAngles(const Eigen::Matrix3f R)
{
    // This function was adapted from
    // https://stackoverflow.com/questions/76671343/calculating-euler-angles-from-rotation-matrix-in-c
    Vector3f ret;
    //    Matrix would be Rx.Ry.Rz
    ret(1) = asin(R(0, 2)); // Unique angle in [-pi/2,pi/2]

    if (abs(abs(R(0, 2)) - 1.0) < EPS) // Yuk! Gimbal lock. Infinite choice of X and Z
    {
        ret(0) = atan2(R(2, 1), R(1, 1)); // One choice amongst many
        ret(2) = 0.0;
    }
    else // Unique solutions in (-pi,pi]
    {
        ret(0) = atan2(-R(1, 2), R(2, 2)); // atan2 gives correct quadrant and unique solutions
        ret(2) = atan2(-R(0, 1), R(0, 0));
    }
    return ret;
}