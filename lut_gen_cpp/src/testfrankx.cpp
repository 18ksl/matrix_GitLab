#include <Eigen/Eigen>
#include <iostream>
#include <chrono>
#include <frankx/frankx.hpp>
#include <franka/robot.h>

using namespace frankx;
int main(int argc, char *argv[])
{
    // Connect to the robot
    Robot robot("172.16.0.2");

    robot.automaticErrorRecovery();
    robot.setDefaultBehavior();
    auto joint_motion = JointMotion({-1.8119446041, 1.1791089121, 1.7571002245, -2.141621800, -1.1433693913, 1.6330460616, -0.4321716643});
    auto joint_data = MotionData().withDynamicRel(0.2);
    robot.move(joint_motion, joint_data);
    return 0;
}