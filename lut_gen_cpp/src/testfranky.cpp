#include <Eigen/Eigen>
#include <iostream>
#include <chrono>
#include <franky.hpp>
#include "util.cpp"
// #include <franka/robot.h>
#include <array>
#include <thread>
using namespace std::chrono_literals;

using namespace franky;
typedef Eigen::Matrix<double, 7, 1> Vector7d;
typedef Eigen::Matrix<double, 6, 1> Vector6d;
// using franky::Robot::ScalarOrArray;
// template <size_t dims>

// using ScalarOrArray = std::variant<double, std::array<double, dims>, Eigen::Vector<double, dims>>;

// using ScalarOrArray = std::variant< double, std::array< double, dims >, Eigen::Vector< double, dims > >

int main(int argc, char *argv[])
{
    // // Connect to the robot
    Robot robot("172.16.0.2");
    Vector7d utorque_thresh{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0};
    Vector6d uforce_thresh{100.0, 100.0, 100.0, 100.0, 100.0, 100.0};
    Vector7d ltorque_thresh{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    Vector6d lforce_thresh{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    robot.setCollisionBehavior(
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});
    robot.automaticErrorRecovery();

    // Define the position vector
    Vector7d p1, p2, p3;
    p1 << -2.5, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;
    p2 << 2.5, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;
    p3 << 0, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;

    // Create the waypoints
    Waypoint<JointState> w1({
        JointState(p1),              // JointState initialization
        ReferenceType::Absolute,     // Reference type
        RelativeDynamicsFactor(0.95) // Relative dynamics factor
    });
    Waypoint<JointState> w2({
        JointState(p2),              // JointState initialization
        ReferenceType::Absolute,     // Reference type
        RelativeDynamicsFactor(0.95) // Relative dynamics factor
    });
    Waypoint<JointState> w3({
        JointState(p3),              // JointState initialization
        ReferenceType::Absolute,     // Reference type
        RelativeDynamicsFactor(0.95) // Relative dynamics factor
    });

    // Create the motion
    auto motion1 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w1});
    auto motion2 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w2});
    auto motion3 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w3});
    auto allmotion = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w1, w2, w3});

    // Move the robot
    bool async = false;
    robot.move(motion1, async);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot.move(motion2, async);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot.move(motion3, async);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    robot.move(allmotion);

    // Commented out code used for debugging and figuring out how to do shit, left here in case I need it later

    // Vector7d p1{0.5, 0.3, 0.3, -1.4, 0.1, 1.8, 0.7};
    // RelativeDynamicsFactor rel(1.0);
    // JointState joint_state(p1);
    // Waypoint<JointState> waypoint({p1, ReferenceType::Absolute, rel});
    // // JointWaypointMotion jwp({waypoint});
    // auto jwp({waypoint});
    // // std::shared_ptr<Motion<franka::JointPositions>> idk
    // // auto idk(WaypointMotion<franka::JointPositions, JointState> waypoint);
    // bool async = true;
    // auto motion = std::make_shared<JointWaypointMotion>(jwp);
    // robot.move(motion);

    return 0;
}