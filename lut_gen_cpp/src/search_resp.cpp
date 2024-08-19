#include <memory>
#include <Eigen/Eigen>
#include <iostream>
#include <chrono>
#include <franky.hpp>
#include "rclcpp/rclcpp.hpp"
#include "messages_cpp/msg/searchresp.hpp"
#include <array>
#include <thread>

using std::placeholders::_1;
using namespace std::chrono_literals;
using namespace franky;
typedef Eigen::Matrix<double, 7, 1> Vector7d;
typedef Eigen::Matrix<double, 6, 1> Vector6d;

class SearchResponse : public rclcpp::Node
{
public:
    SearchResponse()
        : Node("search_response"), robot("172.16.0.2") // Connect to the robot
    {
        subscription_ = this->create_subscription<messages_cpp::msg::Searchresp>(
            "Search_Response", 1, std::bind(&SearchResponse::topic_callback, this, _1));
        // Set robot behaviour to allow for fastest response by modifying torque and force behaviour
        // robot.setCollisionBehavior(
        //     {{0.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
        //     {{0.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
        //     {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
        //     {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}});
        // Set the collision behavior.
        // std::array<double, 7> lower_torque_thresholds_nominal{
        //     {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.}};
        // std::array<double, 7> upper_torque_thresholds_nominal{
        //     {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0}};
        // std::array<double, 7> lower_torque_thresholds_acceleration{
        //     {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0}};
        // std::array<double, 7> upper_torque_thresholds_acceleration{
        //     {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0}};
        // std::array<double, 6> lower_force_thresholds_nominal{{30.0, 30.0, 30.0, 25.0, 25.0, 25.0}};
        // std::array<double, 6> upper_force_thresholds_nominal{{40.0, 40.0, 40.0, 35.0, 35.0, 35.0}};
        // std::array<double, 6> lower_force_thresholds_acceleration{{30.0, 30.0, 30.0, 25.0, 25.0, 25.0}};
        // std::array<double, 6> upper_force_thresholds_acceleration{{40.0, 40.0, 40.0, 35.0, 35.0, 35.0}};
        // robot.setCollisionBehavior(
        //     lower_torque_thresholds_acceleration, upper_torque_thresholds_acceleration,
        //     lower_torque_thresholds_nominal, upper_torque_thresholds_nominal,
        //     lower_force_thresholds_acceleration, upper_force_thresholds_acceleration,
        //     lower_force_thresholds_nominal, upper_force_thresholds_nominal);
        // robot.setJointImpedance({{3000, 3000, 3000, 2500, 2500, 2000, 2000}});

        // robot.setCollisionBehavior({{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
        //                            {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0, 100.0}},
        //                            {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
        //                            {{100.0, 100.0, 100.0, 100.0, 100.0, 100.0}});

        robot.setCollisionBehavior(
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});

        // Automatic function to reset the robot
        robot.automaticErrorRecovery();
        RCLCPP_INFO(this->get_logger(), "Connection established.");

        // timer_ = this->create_wall_timer(
        // 1ms, std::bind(&SearchResponse::timer_callback, this));
        // forward = 1;
    }

private:
    void topic_callback(const messages_cpp::msg::Searchresp::SharedPtr msg)
    {
        auto path_size = msg->path.size();
        std::vector<JointState> path;
        Vector7d temp;

        for (int i = 0; i < path_size; i++)
        {
            Vector7d vec;
            vec << msg->path[i].q[0], msg->path[i].q[1], msg->path[i].q[2], msg->path[i].q[3], msg->path[i].q[4], msg->path[i].q[5], msg->path[i].q[6];
            Waypoint<JointState> w({JointState(vec),
                                    ReferenceType::Absolute,
                                    RelativeDynamicsFactor(0.5)});

            path.push_back(w);
            auto motion = std::make_shared<JointWaypointMotion>(std::vector{w});
            // auto motion = std::make_shared<JointMotion>(JointState(vec),
            //                                             ReferenceType::Absolute,
            //                                             RelativeDynamicsFactor(0.25));
            robot.move(motion, true);
        }

        // auto path_size = msg->path.size();
        // std::vector<JointState> path;
        // Vector7d temp;
        // for (int i = 0; i < path_size; i++)
        // {
        //     Vector7d vec;
        //     vec << msg->path[i].q[0], msg->path[i].q[1], msg->path[i].q[2], msg->path[i].q[3], msg->path[i].q[4], msg->path[i].q[5], msg->path[i].q[6];

        //     auto motion = std::make_shared<JointMotion>(JointState(vec),
        //                                                  ReferenceType::Absolute,
        //                                                  RelativeDynamicsFactor(0.25));
        //     robot.move(motion, true);
        // }
        
        // RCLCPP_INFO(this->get_logger(), "Done Motion.");
    }
    franky::Affine mk_affine(double x, double y, double z, double a = 0, double b = 0, double c = 0)
    {
        return franky::Affine().fromPositionOrientationScale(
            Eigen::Vector3d({x, y, z}),
            Eigen::EulerAngles<double, Eigen::EulerSystemXYZ>({a, b, c}),
            Eigen::Vector3d::Ones());
    }
    // void timer_callback()
    // {
    //     Vector7d p1, p2, p3;
    //     p1 << -1.5, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;
    //     p2 << 1.5, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;
    //     p3 << 0, -0.785, 0, -3 * 0.785, 0, M_PI_2, 0.785;

    //     // Create the waypoints
    //     Waypoint<JointState> w1({
    //         JointState(p1),             // JointState initialization
    //         ReferenceType::Absolute,    // Reference type
    //         RelativeDynamicsFactor(0.5) // Relative dynamics factor
    //     });
    //     Waypoint<JointState> w2({
    //         JointState(p2),             // JointState initialization
    //         ReferenceType::Absolute,    // Reference type
    //         RelativeDynamicsFactor(0.5) // Relative dynamics factor
    //     });
    //     Waypoint<JointState> w3({
    //         JointState(p3),             // JointState initialization
    //         ReferenceType::Absolute,    // Reference type
    //         RelativeDynamicsFactor(0.5) // Relative dynamics factor
    //     });

    //     // Create the motion
    //     auto allmotion = std::make_shared<JointWaypointMotion>(std::vector<Waypoint<JointState>>{w1, w2, w3});
    //     robot.move(allmotion);
    // }
    rclcpp::Subscription<messages_cpp::msg::Searchresp>::SharedPtr subscription_;
    Robot robot;
    rclcpp::TimerBase::SharedPtr timer_;
    bool forward;
};

int main(int argc, char *argv[])
{

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchResponse>());
    rclcpp::shutdown();
    return 0;
}