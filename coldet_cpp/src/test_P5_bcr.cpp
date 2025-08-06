#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Quaternion.h>
#include "libcomm/util/constants.h"

class TestP5Broadcaster : public rclcpp::Node
{
public:
    TestP5Broadcaster() : Node("test_p5_broadcaster")
    {
        // Create transform broadcaster
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
        
        // Create transform listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        
        // Create timer to publish transform at 10Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1),
            std::bind(&TestP5Broadcaster::broadcast_transform, this));
            
        RCLCPP_INFO(this->get_logger(), "Test P5 Broadcaster started. Broadcasting panda_link5_shifted frame.");
    }

private:
    void broadcast_transform()
    {
        try
        {
            // Get the current transform from base_link to panda_link5
            geometry_msgs::msg::TransformStamped base_to_link5;
            base_to_link5 = tf_buffer_->lookupTransform(
                "panda_link0", "panda_link5", tf2::TimePointZero);
            
            // Create a new transform that is shifted 30cm in the z direction
            geometry_msgs::msg::TransformStamped shifted_transform;
            shifted_transform.header.stamp = this->now();
            shifted_transform.header.frame_id = "panda_link5";  // Parent frame
            shifted_transform.child_frame_id = "panda_link5_shifted";  // Child frame
            
            // Set the translation (30cm = 0.3m in z direction)
            shifted_transform.transform.translation.x = 0.0;
            shifted_transform.transform.translation.y = 0.0;
            shifted_transform.transform.translation.z = -LW/100;  // 30cm shift, convert to metres
            
            // Set the rotation (no rotation, keep same orientation)
            shifted_transform.transform.rotation.x = 0.0;
            shifted_transform.transform.rotation.y = 0.0;
            shifted_transform.transform.rotation.z = 0.0;
            shifted_transform.transform.rotation.w = 1.0;
            
            // Broadcast the transform
            tf_broadcaster_->sendTransform(shifted_transform);
            
            // // Log the transform periodically (every 50 iterations = 5 seconds)
            // static int counter = 0;
            // if (++counter % 50 == 0)
            // {
            //     RCLCPP_INFO(this->get_logger(), 
            //         "Broadcasting transform: panda_link5 -> panda_link5_shifted (z + %f cm)", LW/100);
            // }
        }
        catch (tf2::TransformException &ex)
        {
            RCLCPP_WARN(this->get_logger(), "Could not get transform: %s", ex.what());
        }
    }

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<TestP5Broadcaster>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
