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
            "Detected_Dartlist", 1, std::bind(&DartPublisher::cube_callback, this, std::placeholders::_1));

        array_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("Dart_Location", 1);
        marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("Obj_Location", 1);
    }

private:
    void topic_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        visualization_msgs::msg::Marker del;
        del.header.frame_id = "world";

        del.action = visualization_msgs::msg::Marker::DELETEALL;
        // marker_pub->publish(del);

        // Regex to match "dart" followed by digits
        const std::regex reg("dart_\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = "world";
            marker.id = stoi(msg.name.substr(5));
            // marker.header.stamp = this->get_clock()->now();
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
    void line_callback(const matrix_msgs::msg::Dartlist &msg)
    {
        visualization_msgs::msg::MarkerArray array;
        visualization_msgs::msg::Marker marker;
        geometry_msgs::msg::Point p1, p2;

        for (int i = 0; i < msg.length; i++)
        {
            if (!msg.dart[i].name.empty())
            {
                marker.header.frame_id = "world";
                marker.action = visualization_msgs::msg::Marker::ADD;
                marker.type = visualization_msgs::msg::Marker::LINE_LIST; // Use LINE_LIST for separate lines
                marker.scale.x = 0.01;
                marker.color.r = 0.0f;
                marker.color.a = 1.0;
                marker.pose.orientation.x = 0;
                marker.pose.orientation.y = 0;
                marker.pose.orientation.z = 0;
                marker.pose.orientation.w = 1;

                marker.id = stoi(msg.dart[i].name.substr(5));
                // marker.header.stamp = this->get_clock()->now();
                marker.color.g = 1.0f - (0.1 * i);
                marker.color.b = 0.0f + (0.1 * i);
                marker.points.clear(); // Clear points for each new marker

                const double dt = 0.2; // Time step in seconds

                for (int j = 0; j < 4; j++) // One fewer iteration to create line pairs
                {
                    double t1 = dt * j;
                    double t2 = dt * (j + 1);

                    // First point of the line
                    p1.x = msg.dart[i].pos.x + t1 * msg.dart[i].vel.x;
                    p1.y = msg.dart[i].pos.y + t1 * msg.dart[i].vel.y;
                    p1.z = msg.dart[i].pos.z + t1 * msg.dart[i].vel.z + 0.5 * msg.dart[i].acc.z * t1 * t1;

                    // Second point of the line
                    p2.x = msg.dart[i].pos.x + t2 * msg.dart[i].vel.x;
                    p2.y = msg.dart[i].pos.y + t2 * msg.dart[i].vel.y;
                    p2.z = msg.dart[i].pos.z + t2 * msg.dart[i].vel.z + 0.5 * msg.dart[i].acc.z * t2 * t2;

                    // Add the line segment
                    marker.points.push_back(p1);
                    marker.points.push_back(p2);
                }
                array.markers.push_back(marker);
            }
        }
        array_pub->publish(array);
    }

    void cube_callback(const matrix_msgs::msg::Dartlist &msg)
    {
        visualization_msgs::msg::MarkerArray array;
        visualization_msgs::msg::Marker marker;
        geometry_msgs::msg::Point p1, p2;

        for (int i = 0; i < msg.length; i++)
        {
            if (!msg.dart[i].name.empty())
            {
                marker.header.frame_id = "world";
                marker.type = visualization_msgs::msg::Marker::CUBE; // Use LINE_LIST for separate lines
                marker.scale.x = 0.01;
                marker.scale.y = 0.01;
                marker.scale.z = 0.01;
                marker.color.r = 0.0f;
                marker.color.a = 1.0;
                marker.pose.orientation.x = 0;
                marker.pose.orientation.y = 0;
                marker.pose.orientation.z = 0;
                marker.pose.orientation.w = 1;

                marker.id = stoi(msg.dart[i].name.substr(5));
                marker.header.stamp = this->get_clock()->now();
                marker.color.g = 1.0f - (0.1 * i);
                marker.color.b = 0.0f + (0.1 * i);
                // marker.points.clear(); // Clear points for each new marker

                const double dt = 0.2; // Time step in seconds
                marker.pose.position.x = msg.dart[i].pos.x;
                marker.pose.position.y = msg.dart[i].pos.y;
                marker.pose.position.z = msg.dart[i].pos.z;
                // for (int j = 0; j < 4; j++) // One fewer iteration to create line pairs
                // {
                //     double t1 = dt * j;
                //     double t2 = dt * (j + 1);

                //     // First point of the line
                //     p1.x = msg.dart[i].pos.x + t1 * msg.dart[i].vel.x;
                //     p1.y = msg.dart[i].pos.y + t1 * msg.dart[i].vel.y;
                //     p1.z = msg.dart[i].pos.z + t1 * msg.dart[i].vel.z + 0.5 * msg.dart[i].acc.z * t1 * t1;

                //     // Second point of the line
                //     p2.x = msg.dart[i].pos.x + t2 * msg.dart[i].vel.x;
                //     p2.y = msg.dart[i].pos.y + t2 * msg.dart[i].vel.y;
                //     p2.z = msg.dart[i].pos.z + t2 * msg.dart[i].vel.z + 0.5 * msg.dart[i].acc.z * t2 * t2;

                //     // Add the line segment
                //     marker.points.push_back(p1);
                //     marker.points.push_back(p2);
                // }
                array.markers.push_back(marker);
            }
        }
        array_pub->publish(array);
    }

    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr subscription_;
    rclcpp::Subscription<matrix_msgs::msg::Dartlist>::SharedPtr detected_dart_sub;

    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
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
