#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

using namespace std::chrono_literals;

typedef Eigen::Matrix<float, 2, 1> Vector2f;
class CylPublisher : public rclcpp::Node
{
public:
    CylPublisher()
        : Node("cyl_publisher")
    {
        array_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker_array", 1);
        // Declare and acquire `target_frame` parameter

        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_ = this->create_wall_timer(
            1ms, std::bind(&CylPublisher::timer_callback, this));

        blaster_sub = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&CylPublisher::blaster_callback, this, std::placeholders::_1));

        cyl_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("cyl_check", 1);


        tf_broadcaster_ =
            std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

private:
    void timer_callback()
    {
        std::string msg;
        geometry_msgs::msg::TransformStamped t;
        visualization_msgs::msg::Marker marker, marker2;
        visualization_msgs::msg::MarkerArray list;
        matrix_msgs::msg::Searchreq EE;

        matrix_msgs::msg::Searchreq request;

        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                // RCLCPP_INFO(this->get_logger(), "Could not transform: %s", ex.what());
                return false;
            }
        };

        auto check_cylinder = [&](const std::string &source_frame, double radius, double height, const double z, bool is_effector = false)
        {
            if (!lookup_transform("world", source_frame))
                return;

            Eigen::Vector3d link(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
            Eigen::Vector4d linkq(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
            Eigen::Matrix3d rot;
            rot = q2R(linkq(0), linkq(1), linkq(2), linkq(3));
            Eigen::Vector3d cyl_axis = rot * Eigen::Vector3d(0, 0, 1); // why is this transposed
            Eigen::Vector3d shift = rot * Eigen::Vector3d(0, 0, z);    // why is this transposed
            // RCLCPP_INFO(this->get_logger(), "Cyl Shift: %0.3f %0.3f %0.3f", shift(0), shift(1), shift(2));

            link += shift;

            // publish marker
            visualization_msgs::msg::Marker cyl;
            cyl.header.frame_id = "world";
            cyl.id = stoi(source_frame.substr(10));
            cyl.header.stamp = this->get_clock()->now();
            cyl.type = visualization_msgs::msg::Marker::CYLINDER;
            cyl.scale.x = radius;
            cyl.scale.y = radius;
            cyl.scale.z = height;
            cyl.color.r = 0.0f;
            cyl.color.g = 1.0f;
            cyl.color.b = 0.0f;
            cyl.color.a = 1.0;
            cyl.pose.position.x = link(0);// + shift(0);
            cyl.pose.position.y = link(1);// + shift(1);
            cyl.pose.position.z = link(2);// + shift(2);
            cyl.pose.orientation.x = linkq(0);
            cyl.pose.orientation.y = linkq(1);
            cyl.pose.orientation.z = linkq(2);
            cyl.pose.orientation.w = linkq(3);

            list.markers.push_back(cyl);

        };
        check_cylinder("panda_link7", 0.1, 0.2, -0.1, true);  // End Effector Cylinder
        check_cylinder("panda_link5", 0.125, 0.35, -0.15);   // Third Cylinder
        check_cylinder("panda_link4", 0.05, 0.25, 0);      // Elbow Cylinder
        check_cylinder("panda_link3", 0.125, 0.3, -0.15);   // Second Cylinder
        check_cylinder("panda_link1", 0.125, 0.25, -0.05); // Base Cylinder

        cyl_pub->publish(list);

    }

    const Eigen::Vector4d R2q(const Eigen::Matrix3d &R)
    {
        double w, x, y, z;

        w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<double>(0)));
        x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<double>(0)));
        y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<double>(0)));
        z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<double>(0)));

        if (R(2, 1) < R(1, 2))
            x = -x;
        if (R(0, 2) < R(2, 0))
            y = -y;
        if (R(1, 0) < R(0, 1))
            z = -z;

        Eigen::Vector4d q;
        q << w, x, y, z;
        return q;
    }
    const Eigen::Matrix3d q2R(double x, double y, double z, double w)
    {
        double n2 = w * w + x * x + y * y + z * z;
        Eigen::Matrix3d R;
        Eigen::Matrix3d r;
        r << -y * y - z * z,
            x * y - w * z,
            x * z + w * y,
            x * y + w * z,
            -x * x - z * z,
            y * z - w * x,
            x * z - w * y,
            y * z + w * x,
            -x * x - y * y;
        R = Eigen::Matrix3d::Identity() + (2 / n2) * r;
        return R;
    }

    void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    {
        // Get the registration transform and store in T
        double x = msg.transform.rotation.x;
        double y = msg.transform.rotation.y;
        double z = msg.transform.rotation.z;
        double w = msg.transform.rotation.w;
        Eigen::Matrix3d R = q2R(x, y, z, w);

        x = msg.transform.translation.x;
        y = msg.transform.translation.y;
        z = msg.transform.translation.z;
        Eigen::Vector3d p;
        p << x, y, z;
        T.block(0, 0, 3, 3) = R;
        T.block(0, 3, 3, 1) = p;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;
        // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
    }
    const Eigen::Vector3d qv(double x, double y, double z, double w, const Eigen::Vector3d &vin)
    {
        Eigen::Vector3d vout, q, a, b;
        q << x, y, z;
        a = q.cross(vin);
        a = a + w * vin;
        b = q.cross(a);
        vout = vin + 2 * b;
        return vout;
    }
    void blaster_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        // get robot EE and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z;
            Eigen::Vector3d v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cyl_pub;
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4d T;
    Eigen::Vector3d blasterPos, blasterDir;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CylPublisher>());
    rclcpp::shutdown();
    return 0;
}