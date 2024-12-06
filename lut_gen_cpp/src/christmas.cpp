#include <Eigen/Eigen>
#include <iostream>
#include <chrono>
#include <franky.hpp>
#include "util.cpp"
#include <array>
#include <thread>
using namespace std::chrono_literals;

using namespace franky;
typedef Eigen::Matrix<double, 7, 1> Vector7d;
typedef Eigen::Matrix<double, 6, 1> Vector6d;

int main(int argc, char *argv[])
{
    // Connect to robot and gripper
    Robot robot("172.16.0.2");
    Gripper gripper("172.16.0.2");

    // Set collision behavior and recover from errors
    robot.setCollisionBehavior(
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
        {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});
    robot.automaticErrorRecovery();

    // Define three positions (adjust these values as needed for your setup)
    Vector7d p1, p4, p2, p3;
    p1 << 0.7185871724266755, -1.4179172436566674, -2.8568833613813975, -1.2628521517406843, -0.8956033863880567, 1.2214834503067864, 0.5982013607025146; // Pickup position
    p2 << -1.5119185309472836, 0.3682248859650907, -0.1653921295284621, -1.3465602831293417, 0.11702397691541248, 1.7513970865568944, 0.5162592598237348;
    p3 << 0, 0.3682248859650907, -0.1653921295284621, -1.3465602831293417, 0.11702397691541248, 1.7513970865568944, -1.562592598237348; // Place position
    p4 << 0.785, -0.785, 0.0, -2.35, 0.0, 1.57, 0.785;                                                                                    // Home position

    // Create waypoints
    Waypoint<JointState> w1({JointState(p1), ReferenceType::Absolute, RelativeDynamicsFactor(0.2)});
    Waypoint<JointState> w2({JointState(p2), ReferenceType::Absolute, RelativeDynamicsFactor(0.2)});
    Waypoint<JointState> w3({JointState(p3), ReferenceType::Absolute, RelativeDynamicsFactor(0.2)});
    Waypoint<JointState> w4({JointState(p4), ReferenceType::Absolute, RelativeDynamicsFactor(0.2)});

    // Create motions
    auto motion1 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w1});
    auto motion2 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w2});
    auto motion3 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w3});
    auto motion4 = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w4});

    // Execute sequence
    std::cout << "Moving to pickup position..." << std::endl;
    robot.move(motion1);

    std::cout << "Waiting 5 seconds..." << std::endl;
    std::this_thread::sleep_for(5s);

    std::cout << "Closing gripper..." << std::endl;
    gripper.grasp(0.05, 0.1, 60.0, 0.1, 0.1);

    // robot.move(motion2);

    std::cout << "Moving to place position..." << std::endl;
    robot.move(motion3);

    std::cout << "Opening gripper..." << std::endl;
    gripper.move(0.08, 0.1);

    std::cout << "Moving to final position..." << std::endl;
    robot.move(motion4);

    return 0;
}
