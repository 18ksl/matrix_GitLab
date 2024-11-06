#include <memory>
#include <regex>
#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "matrix_msgs/msg/dartlist.hpp"
#include "geometry_msgs/msg/point.hpp"

using namespace std::chrono_literals;

using std::placeholders::_1;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector3d = Eigen::Matrix<double, 3, 1>;

class DartPublisher : public rclcpp::Node
{
public:
    DartPublisher()
        : Node("dart_publisher")
    {
        // subscription_ = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
        //     "ViconSystem", 1, std::bind(&DartPublisher::topic_callback, this, std::placeholders::_1));

        detected_dart_sub = this->create_subscription<matrix_msgs::msg::Dartlist>(
            "Detected_Dartlist", 1, std::bind(&DartPublisher::topic2_callback, this, std::placeholders::_1));

        marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("Dart_Location", 1);
    }

private:
    void topic_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        visualization_msgs::msg::Marker del;
        del.header.frame_id = "world";

        del.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_pub->publish(del);

        // Regex to match "dart" followed by digits
        const std::regex reg("dart_\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "world";
            marker.id = stoi(msg.name.substr(5));
            marker.header.stamp = this->get_clock()->now();
            marker.action = 0;
            marker.type = visualization_msgs::msg::Marker::CUBE;
            marker.scale.x = 0.1;
            marker.scale.y = 0.1;
            marker.scale.z = 0.1;
            marker.color.r = 0.0f;
            marker.color.g = 1.0f;
            marker.color.b = 0.0f;
            marker.color.a = 1.0;

            marker.pose.position.x = msg.x;
            marker.pose.position.y = msg.y;
            marker.pose.position.z = msg.z;
            marker.pose.orientation.x = 0;
            marker.pose.orientation.y = 0;
            marker.pose.orientation.z = 0;
            marker.pose.orientation.w = 1;
            marker_pub->publish(marker);
        }
    }
    void topic2_callback(const matrix_msgs::msg::Dartlist &msg)
    {
        visualization_msgs::msg::Marker marker;
        visualization_msgs::msg::Marker del;
        geometry_msgs::msg::Point p;
        for (int i = 0; i < msg.length; i++)
        {
            if (!msg.dart[i].name.empty())
            {

                marker.header.frame_id = "world";
                marker.action = 0;
                marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
                marker.scale.x = 0.01;
                // marker.scale.y = 0.1;
                // marker.scale.z = 0.1;
                marker.color.r = 0.0f;
                marker.color.a = 1.0;
                marker.pose.orientation.x = 0;
                marker.pose.orientation.y = 0;
                marker.pose.orientation.z = 0;
                marker.pose.orientation.w = 1;

                del.header.frame_id = "world";
                del.action = visualization_msgs::msg::Marker::DELETEALL;
                marker_pub->publish(del);
                marker.id = stoi(msg.dart[i].name.substr(5));
                marker.header.stamp = this->get_clock()->now();
                marker.color.g = 1.0f - (0.1 * i);
                marker.color.b = 0.0f + (0.1 * i);
                for (int j = 0; j < 5; j++)
                {
                    p.x = msg.dart[i].pos.x + 2 * j * msg.dart[i].vel.x;
                    p.y = msg.dart[i].pos.y + 2 * j * msg.dart[i].vel.y;
                    p.z = msg.dart[i].pos.z + 2 * j * msg.dart[i].vel.z;
                    marker.points.push_back(p);
                }
                marker_pub->publish(marker);
            }
        }
    }

    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr subscription_;
    rclcpp::Subscription<matrix_msgs::msg::Dartlist>::SharedPtr detected_dart_sub;

    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DartPublisher>());
    rclcpp::shutdown();
    return 0;
}
