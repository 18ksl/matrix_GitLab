#include <memory>
#include <Eigen/Eigen>
#include <iostream>
#include <chrono>
#include <franky.hpp>
#include "rclcpp/rclcpp.hpp"
#include "messages_cpp/msg/searchresp.hpp"
#include <array>
#include <thread>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "lut_gen_cpp/fkin.h"

using std::placeholders::_1;
using namespace std::chrono_literals;
using namespace franky;

class SearchResponse : public rclcpp::Node
{
public:
    SearchResponse()
        : Node("search_response"), robot("172.16.0.2") // Connect to the robot
    {
        subscription_ = this->create_subscription<messages_cpp::msg::Searchresp>(
            "Search_Response", 1, std::bind(&SearchResponse::topic_callback, this, _1));

        tf_broadcaster_ =
            std::make_unique<tf2_ros::TransformBroadcaster>(*this);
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

        timer_ = this->create_wall_timer(
            1ms, std::bind(&SearchResponse::timer_callback, this));
        // forward = 1;
    }

private:
    void topic_callback(const messages_cpp::msg::Searchresp::SharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "search response topic callback");
        auto path_size = msg->path.size();
        std::vector<JointState> path;
        Vector7d temp;

        for (int i = 0; i < path_size; i++)
        {
            Vector7d vec;
            vec << msg->path[i].q[0], msg->path[i].q[1], msg->path[i].q[2], msg->path[i].q[3], msg->path[i].q[4], msg->path[i].q[5], msg->path[i].q[6];
            for (int j = 0; j < 7; j++)
            {
                if (isnan(vec(j)))
                    vec(j) = 0;
            }
            Waypoint<JointState> w({JointState(vec),
                                    ReferenceType::Absolute,
                                    RelativeDynamicsFactor(0.5)});

            // path.push_back(w);
            auto motion = std::make_shared<JointWaypointMotion>(std::vector{w});

            robot.move(motion, true);
        }
    }
    franky::Affine mk_affine(double x, double y, double z, double a = 0, double b = 0, double c = 0)
    {
        return franky::Affine().fromPositionOrientationScale(
            Eigen::Vector3d({x, y, z}),
            Eigen::EulerAngles<double, Eigen::EulerSystemXYZ>({a, b, c}),
            Eigen::Vector3d::Ones());
    }
    void timer_callback()
    {
        // RCLCPP_INFO(this->get_logger(), "search response timer callback");

        currentpose = robot.currentJointPositions();
        // Need to use forward kinematics to get positions and publish these
        fkin_pose_t currentgeometry = FKin(currentpose);
        geometry_msgs::msg::TransformStamped t;
        // RCLCPP_INFO(this->get_logger(), "before for loop");

        for (int i = 1; i < 7; i++)
        {
            t.header.stamp = this->get_clock()->now();
            t.header.frame_id = "panda_link0";
            t.child_frame_id = "panda_link" + std::to_string(i);
            // RCLCPP_INFO(this->get_logger(), ("panda_link" + std::to_string(i)).c_str());

            t.transform.translation.x = currentgeometry.link[i-1].translation(0);
            t.transform.translation.y = currentgeometry.link[i-1].translation(1);
            t.transform.translation.z = currentgeometry.link[i-1].translation(2);
            t.transform.rotation.x = currentgeometry.link[i-1].rotation(0);
            t.transform.rotation.y = currentgeometry.link[i-1].rotation(1);
            t.transform.rotation.z = currentgeometry.link[i-1].rotation(2);
            t.transform.rotation.w = currentgeometry.link[i-1].rotation(3);
            tf_broadcaster_->sendTransform(t);
        }
    }
    rclcpp::Subscription<messages_cpp::msg::Searchresp>::SharedPtr subscription_;
    Robot robot;
    rclcpp::TimerBase::SharedPtr timer_;
    bool forward;
    franky::Vector7d currentpose;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char *argv[])
{

    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchResponse>());
    rclcpp::shutdown();
    return 0;
}