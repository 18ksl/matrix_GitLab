#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2/exceptions.h>
#include "libcomm/util/constants.h"

class SplineVisualizer : public rclcpp::Node
{
public:
    SplineVisualizer() : Node("spline_visualizer")
    {
        // Create transform listener
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        
        // Create marker publisher
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "spline_markers", 10);
        
        // Create timer to update markers at 10Hz
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&SplineVisualizer::update_markers, this));
            
        RCLCPP_INFO(this->get_logger(), "Spline Visualizer started. Publishing cube markers at spline positions.");
    }

private:
    void update_markers()
    {
        auto marker_array = visualization_msgs::msg::MarkerArray();
        
        // Define the spline links we want to visualize
        const char* links[] = {"panda_link1", "panda_link3", "panda_link5_shifted", "panda_link5", "panda_link7", "panda_link8"};
        const char* link_names[] = {"link1", "link3", "link5_shifted", "link5", "link7", "end_effector"};
        const int num_links = 6;
        
        // Colors for different links (RGB)
        const double colors[][3] = {
            {1.0, 0.0, 0.0},  // Red for link1
            {0.0, 1.0, 0.0},  // Green for link3
            {0.0, 0.0, 1.0},  // Blue for link5_shifted
            {1.0, 1.0, 0.0},  // Yellow for link5
            {1.0, 0.0, 1.0},  // Magenta for link7
            {0.0, 1.0, 1.0}   // Cyan for end_effector
        };
        
        // Sizes for different links (in meters)
        const double sizes[] = {0.05, 0.03, 0.03, 0.03, 0.03, 0.04};
        
        for (int i = 0; i < num_links; i++)
        {
            try
            {
                // Get transform from base to current link
                geometry_msgs::msg::TransformStamped transform;
                transform = tf_buffer_->lookupTransform(
                    "panda_link0", links[i], tf2::TimePointZero);
                
                // Create marker for this link
                auto marker = visualization_msgs::msg::Marker();
                marker.header.frame_id = "panda_link0";
                marker.header.stamp = this->now();
                marker.ns = "spline_points";
                marker.id = i;
                marker.type = visualization_msgs::msg::Marker::CUBE;
                marker.action = visualization_msgs::msg::Marker::ADD;
                
                // Set position
                marker.pose.position.x = transform.transform.translation.x;
                marker.pose.position.y = transform.transform.translation.y;
                marker.pose.position.z = transform.transform.translation.z;
                
                // Set orientation (same as the link)
                marker.pose.orientation.x = transform.transform.rotation.x;
                marker.pose.orientation.y = transform.transform.rotation.y;
                marker.pose.orientation.z = transform.transform.rotation.z;
                marker.pose.orientation.w = transform.transform.rotation.w;
                
                // Set size
                marker.scale.x = sizes[i];
                marker.scale.y = sizes[i];
                marker.scale.z = sizes[i];
                
                // Set color
                marker.color.r = colors[i][0];
                marker.color.g = colors[i][1];
                marker.color.b = colors[i][2];
                marker.color.a = 0.8;  // Slightly transparent
                
                // Set lifetime (markers will disappear after 1 second if not updated)
                marker.lifetime = rclcpp::Duration::from_seconds(1.0);
                
                marker_array.markers.push_back(marker);
                
                // Log positions periodically
                static int counter = 0;
                if (++counter % 100 == 0)  // Every 10 seconds
                {
                    RCLCPP_INFO(this->get_logger(), 
                        "%s position: (%.3f, %.3f, %.3f)", 
                        link_names[i],
                        marker.pose.position.x,
                        marker.pose.position.y,
                        marker.pose.position.z);
                }
            }
            catch (tf2::TransformException &ex)
            {
                RCLCPP_WARN(this->get_logger(), "Could not get transform for %s: %s", links[i], ex.what());
            }
        }
        
        // Publish the marker array
        marker_pub_->publish(marker_array);
    }

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SplineVisualizer>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
