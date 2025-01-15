#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include "constants.hpp"
using namespace std::chrono_literals;

class TestClient : public rclcpp::Node
{
public:
    TestClient()
        : Node("test_client")
    {
        search_pub = this->create_publisher<matrix_msgs::msg::Searchreq>("Search_Request", 1);

        cart_goal_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
            "CartGoal", 1, std::bind(&TestClient::cart_goal_callback, this, std::placeholders::_1));

        joint_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 1, std::bind(&TestClient::joint_request, this, std::placeholders::_1));

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

private:
    void joint_request(const sensor_msgs::msg::JointState &msg)
    {
        joints = msg;
    }
    void cart_goal_callback(const geometry_msgs::msg::Pose &msg)
    {
        auto search_msg = matrix_msgs::msg::Searchreq();

        try
        {
            geometry_msgs::msg::TransformStamped transform =
                tf_buffer_->lookupTransform("panda_link0", "panda_hand", tf2::TimePointZero);

            search_msg.start.position.x = transform.transform.translation.x * 100;
            search_msg.start.position.y = transform.transform.translation.y * 100;
            search_msg.start.position.z = transform.transform.translation.z * 100;

            RCLCPP_INFO(this->get_logger(), "Start position: x=%.2f, y=%.2f, z=%.2f",
                        search_msg.start.position.x,
                        search_msg.start.position.y,
                        search_msg.start.position.z);

            search_msg.target.position.x = msg.position.x;// + SIZE_X / 2;
            search_msg.target.position.y = msg.position.y;// + SIZE_Y / 2;
            search_msg.target.position.z = msg.position.z;// + SIZE_Z / 2;

            search_msg.start.orientation.w = transform.transform.rotation.w;
            search_msg.start.orientation.x = transform.transform.rotation.x;
            search_msg.start.orientation.y = transform.transform.rotation.y;
            search_msg.start.orientation.z = transform.transform.rotation.z;

            search_pub->publish(search_msg);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_ERROR(this->get_logger(), "Could not transform from base to end effector: %s", ex.what());
            return;
        }
    }
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr search_pub;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    sensor_msgs::msg::JointState joints;
    rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr cart_goal_sub_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TestClient>());
    rclcpp::shutdown();
    return 0;
}