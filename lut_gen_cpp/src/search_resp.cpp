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
        : Node("search_response"), robot("172.168.0.2")
    {
        subscription_ = this->create_subscription<messages_cpp::msg::Searchresp>(
            "Search_Response", 1, std::bind(&SearchResponse::topic_callback, this, _1));
        // // Connect to the robot
        // robot("172.16.0.2");
        robot.setCollisionBehavior(
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});
        robot.automaticErrorRecovery();
    }

private:
    void topic_callback(const messages_cpp::msg::Searchresp::SharedPtr msg) const
    {

        //     RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->data.c_str());
        auto path_size = msg->path.size();
        std::vector<Waypoint<JointState>> path;
        for (int i = 0; i < path_size; i++)
        {
            Waypoint<JointState> w({JointState(Vector7d(msg->path[i].q1,
                                                        msg->path[i].q2,
                                                        msg->path[i].q3,
                                                        msg->path[i].q4,
                                                        msg->path[i].q5,
                                                        msg->path[i].q6,
                                                        msg->path[i].q7)),
                                    ReferenceType::Absolute,
                                    RelativeDynamicsFactor(0.95)});
            path.push_back(w);
        }

        auto motion = std::make_shared<JointWaypointMotion>(path);
        RCLCPP_INFO(this->get_logger(), "Done Motion.");
    }
    rclcpp::Subscription<messages_cpp::msg::Searchresp>::SharedPtr subscription_;
    Robot robot;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchResponse>());
    rclcpp::shutdown();
    return 0;
}