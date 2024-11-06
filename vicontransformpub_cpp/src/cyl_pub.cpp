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

        // First Cylinder--------------------------------------------
        //  Create cylinder 1 at link 0
        Eigen::Vector3f link = -1 * T.block(0, 0, 3, 3).transpose() * T.block(0, 3, 3, 1); // vector to xyz position of base
        // // RCLCPP_INFO(this->get_logger(), "coldet %f %f %f", link0(0), link0(1), link0(2));

        Eigen::Vector4f linkq = R2q(T.block(0, 0, 3, 3).transpose());

        // Create a marker to hold the visuals for RVIZ
        marker.header.frame_id = "panda_link1";
        marker.id = 1;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.scale.x = 0.12;
        marker.scale.y = 0.12;
        marker.scale.z = 0.25;
        marker.color.r = 0.0f;
        marker.color.g = 1.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;
        marker.pose.position.x = 0;
        marker.pose.position.y = 0;
        marker.pose.position.z = 0;
        marker.pose.orientation.x = 0.7071068;
        marker.pose.orientation.y = 0.0;
        marker.pose.orientation.z = 0.0;
        marker.pose.orientation.w = 0.7071068;

        // Add it to the marker list to be published
        list.markers.push_back(marker);

        // Second Cylinder --------------------------------------------
        // Note: The second cylinder temporarily disappears when viewed in Rviz. This is due to TF needing time to lookup the transform of the
        // cylinder with respect to the world. Since this is just a marker for visualization purposes, no time is spent on fixing this which
        // could result in delays to calculating collisions of future cylinders

        // Get the current location of the link with respect to the base
        // while (!tf_buffer_->canTransform("world", "panda_link3", tf2::TimePointZero, 0ms, &msg) && rclcpp::ok())
        // {
        //     RCLCPP_INFO(this->get_logger(), "tryna find link 3");
        // }
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link3", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        // Create a midpoint between joints 2 and 3 for cylinder 2 to be located and publish this as a transform
        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        linkq << t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w;

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link3";
        t.child_frame_id = "cyl2";
        t.transform.translation.x = 0;
        t.transform.translation.y = 0;
        t.transform.translation.z = -0.15;
        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = 0;
        t.transform.rotation.w = 1;
        tf_broadcaster_->sendTransform(t);

        // Create a marker to hold the visuals for RVIZ
        marker.header.frame_id = "cyl2";
        marker.id = 2;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.scale.x = 0.125;
        marker.scale.y = 0.125;
        marker.scale.z = 0.3;
        marker.color.r = 0.0f;
        marker.color.g = 0.0f;
        marker.color.b = 1.0f;
        marker.color.a = 1.0;
        marker.pose.position.x = 0;
        marker.pose.position.y = 0;
        marker.pose.position.z = 0;
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;

        // Add it to the marker list to be published
        list.markers.push_back(marker);

        // Third Cylinder--------------------------------------------
        // Note: The third cylinder temporarily disappears when viewed in Rviz. This is due to TF needing time to lookup the transform of the
        // cylinder with respect to the world. Since this is just a marker for visualization purposes, no time is spent on fixing this which
        // could result in delays to calculating collisions of future cylinders

        // Get the current location of link 5 with respect to the base

        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link5", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        // Create a midpoint between joints 5 and 6 for cylinder 3 to be located and publish this as a transform
        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        linkq << t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w;

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link5";
        t.child_frame_id = "cyl3";
        t.transform.translation.x = 0;
        t.transform.translation.y = 0;
        t.transform.translation.z = -0.1;
        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = 0;
        t.transform.rotation.w = 1;
        // RCLCPP_INFO(this->get_logger(), "coldet %f %f %f %f", link0q(1), link0q(2), link0q(3), link0q(0));
        tf_broadcaster_->sendTransform(t);

        // Create a marker to hold the visuals for RVIZ
        marker.header.frame_id = "cyl3";
        marker.id = 3;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.scale.x = 0.125;
        marker.scale.y = 0.125;
        marker.scale.z = 0.4;
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;

        marker.pose.position.x = 0;
        marker.pose.position.y = 0.05;
        marker.pose.position.z = -0.05;
        marker.pose.orientation.x = -0.0871557;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 0.9961947;
        // Add it to the marker list to be published
        list.markers.push_back(marker);

        // Elbow Cylinder//////////////////////////////////////////////////////////////////////////////////////////////

        // Note: Same as 2nd and 3rd cylinders
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link4", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        marker.header.frame_id = "panda_link4";
        marker.id = 4;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.scale.x = 0.12;
        marker.scale.y = 0.12;
        marker.scale.z = 0.25;
        marker.color.r = 0.5f;
        marker.color.g = 0.5f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;

        marker.pose.position.x = 0;
        marker.pose.position.y = 0;
        marker.pose.position.z = 0;
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;

        list.markers.push_back(marker);

        // End Effector Cylinder//////////////////////////////////////////////////////////////////////////////////////////////

        // Note: Same as 2nd and 3rd cylinders
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link7", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        marker.header.frame_id = "panda_link7";
        marker.id = 5;
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CYLINDER;
        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.scale.z = 0.2;
        marker.color.r = 0.5f;
        marker.color.g = 0.0f;
        marker.color.b = 0.5f;
        marker.color.a = 1.0;

        marker.pose.position.x = 0;
        marker.pose.position.y = 0;
        marker.pose.position.z = 0;
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;
        list.markers.push_back(marker);

        array_pub->publish(list);
    }

    const Eigen::Vector4f R2q(const Eigen::Matrix3f &R)
    {
        float w, x, y, z;

        w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<float>(0)));
        x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<float>(0)));
        y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<float>(0)));
        z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<float>(0)));

        if (R(2, 1) < R(1, 2))
            x = -x;
        if (R(0, 2) < R(2, 0))
            y = -y;
        if (R(1, 0) < R(0, 1))
            z = -z;

        Eigen::Vector4f q;
        q << w, x, y, z;
        return q;
    }
    const Eigen::Matrix3f q2R(float x, float y, float z, float w)
    {
        float n2 = w * w + x * x + y * y + z * z;
        Eigen::Matrix3f R;
        Eigen::Matrix3f r;
        r << -y * y - z * z,
            x * y - w * z,
            x * z + w * y,
            x * y + w * z,
            -x * x - z * z,
            y * z - w * x,
            x * z - w * y,
            y * z + w * x,
            -x * x - y * y;
        R = Eigen::Matrix3f::Identity() + (2 / n2) * r;
        return R;
    }

    void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    {
        // Get the registration transform and store in T
        float x = msg.transform.rotation.x;
        float y = msg.transform.rotation.y;
        float z = msg.transform.rotation.z;
        float w = msg.transform.rotation.w;
        Eigen::Matrix3f R = q2R(x, y, z, w);

        x = msg.transform.translation.x;
        y = msg.transform.translation.y;
        z = msg.transform.translation.z;
        Eigen::Vector3f p;
        p << x, y, z;
        T.block(0, 0, 3, 3) = R;
        T.block(0, 3, 3, 1) = p;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;
        // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
    }
    const Eigen::Vector3f qv(float x, float y, float z, float w, const Eigen::Vector3f &vin)
    {
        Eigen::Vector3f vout, q, a, b;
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
            Eigen::Vector3f v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4f T;
    Eigen::Vector3f blasterPos, blasterDir;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CylPublisher>());
    rclcpp::shutdown();
    return 0;
}