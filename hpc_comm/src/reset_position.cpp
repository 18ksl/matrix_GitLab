#include <rclcpp/rclcpp.hpp>
#include <matrix_msgs/msg/searchreq.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include <chrono>
#include <functional>

using namespace std::chrono_literals;

class ResetPositionNode : public rclcpp::Node
{
public:
    ResetPositionNode() : Node("reset_position_node")
    {
        // Create tf2 buffer and listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        
        // Create publisher for Search Request
        search_pub_ = this->create_publisher<matrix_msgs::msg::Searchreq>(
            "Search_Request", 10);
        
        // Create a timer that fires once after 1 second
        timer_ = this->create_wall_timer(
            1s, std::bind(&ResetPositionNode::send_home_request, this));
        
        RCLCPP_INFO(this->get_logger(), "Reset Position Node started. Will send home position request in 1 second.");
    }

private:
    void send_home_request()
    {
        // Create the search request message
        auto request = matrix_msgs::msg::Searchreq();

        // Get current position from tf2
        geometry_msgs::msg::TransformStamped current_transform;
        try {
            current_transform = tf_buffer_->lookupTransform(
                "panda_link0", "panda_link8", tf2::TimePointZero);
            
            // Convert from meters to cm and use as start position
            request.start.position.x = current_transform.transform.translation.x * 100.0;
            request.start.position.y = current_transform.transform.translation.y * 100.0;
            request.start.position.z = current_transform.transform.translation.z * 100.0;
            
            // Use current orientation
            request.start.orientation.x = current_transform.transform.rotation.x;
            request.start.orientation.y = current_transform.transform.rotation.y;
            request.start.orientation.z = current_transform.transform.rotation.z;
            request.start.orientation.w = current_transform.transform.rotation.w;
            
            RCLCPP_INFO(this->get_logger(), 
                "Current position from tf2: pos=(%.1f, %.1f, %.1f), quat=(%.2f, %.2f, %.2f, %.2f)",
                request.start.position.x, request.start.position.y, request.start.position.z,
                request.start.orientation.x, request.start.orientation.y, 
                request.start.orientation.z, request.start.orientation.w);
                
        } catch (tf2::TransformException &ex) {
            RCLCPP_WARN(this->get_logger(), "Could not get transform: %s", ex.what());
            RCLCPP_WARN(this->get_logger(), "Using default start position");
            
            // Fallback to default position if tf2 fails
            request.start.position.x = 28.0;
            request.start.position.y = 0.0;
            request.start.position.z = 58.0;
            request.start.orientation.x = 0.92;
            request.start.orientation.y = -0.38;
            request.start.orientation.z = 0.0;
            request.start.orientation.w = 0.0;
        }
        
        // Set target position (home position)
        request.target.position.x = 30.0;
        request.target.position.y = 0.0;
        request.target.position.z = 58.0;
        
        // Set target orientation quaternion (0.92, -0.38, 0, 0)
        request.target.orientation.x = 0.92;
        request.target.orientation.y = -0.38;
        request.target.orientation.z = 0.0;
        request.target.orientation.w = 0.0;
        
        // Set elbow position to 4
        request.elbow_posn = 3;
        
        // Publish the request
        search_pub_->publish(request);
        
        RCLCPP_INFO(this->get_logger(), 
            "Sent home position request: start=(%.1f, %.1f, %.1f), target=(%.1f, %.1f, %.1f), elbow=%d",
            request.start.position.x, request.start.position.y, request.start.position.z,
            request.target.position.x, request.target.position.y, request.target.position.z,
            request.elbow_posn);
        
        // Stop the timer so it only sends once
        timer_->cancel();
        
        // Shutdown the node after sending the request
        rclcpp::shutdown();
    }

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr search_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ResetPositionNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}