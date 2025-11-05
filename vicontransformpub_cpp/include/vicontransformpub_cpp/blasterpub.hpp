#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "std_msgs/msg/bool.hpp"


class BlasterPublisher : public rclcpp::Node
{
public:
    BlasterPublisher();

private:
    void pico_callback(const std_msgs::msg::Bool::SharedPtr msg);
    void handle_pose(const ros2_vicon_cpp::msg::Objectros &msg);
    void tf_callback(const geometry_msgs::msg::TransformStamped &msg);
    const Eigen::Matrix3f q2R(float w, float x, float y, float z);
    const Eigen::Vector4f R2q(const Eigen::Matrix3f &R);
    float line_colour;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::string target_frame_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr transform_sub;
    Eigen::Matrix4f T_ME, T_ER;
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr subscription_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pico_sub;
};
