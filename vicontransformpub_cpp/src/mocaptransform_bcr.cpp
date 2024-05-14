#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
// #include "sensor_msgs/msg/joint_state.hpp"
#include <Eigen/Eigen>
#include <fstream>

class MocapFramePublisher : public rclcpp::Node
{
public:
    MocapFramePublisher()
        : Node("mocap_tf_publisher")
    {
        
        // Initialize the transform broadcaster
        tf_static_broadcaster_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

        // transform_sub = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        //     "ViconTransform", 10, std::bind(&MocapFramePublisher::tf_callback, this, std::placeholders::_1));
        std::ifstream ReadFile("registrationData.txt");
        std::string text;
        T_ME = Eigen::Matrix4f::Zero();

        while (!ReadFile.eof())
        {
            // RCLCPP_INFO(this->get_logger(), "getline");

            size_t pos = text.find("TviconFrame = ");
            if (pos != std::string::npos)
            {
                // RCLCPP_INFO(this->get_logger(), "found");
                break;
            }
            getline(ReadFile, text);
        }

        getline(ReadFile, text);
        float value;
        int i = 0;
        int j = 0;

        for (int i = 0; i < 4; i++)
        {
            std::stringstream ss(text);
            for (int j = 0; j < 4; j++)
            {
                ss >> value;
                T_ME(i, j) = value;
            }
            getline(ReadFile, text);
        }
        // RCLCPP_INFO(this->get_logger(), "mocaptransform_bcr");
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", T_ME(0, 0), T_ME(0, 1), T_ME(0, 2), T_ME(0, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", T_ME(1, 0), T_ME(1, 1), T_ME(1, 2), T_ME(1, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", T_ME(2, 0), T_ME(2, 1), T_ME(2, 2), T_ME(2, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", T_ME(3, 0), T_ME(3, 1), T_ME(3, 2), T_ME(3, 3));
        ReadFile.close();

        this->make_transforms();
    }

private:
    const Eigen::Vector4f qconcat(const Eigen::Vector4f q1, const Eigen::Vector4f q2)
    {
        float w1, w2, x1, x2, y1, y2, z1, z2;
        w1 = q1(0);
        x1 = q1(1);
        y1 = q1(2);
        z1 = q1(3);

        w2 = q2(0);
        x2 = q2(1);
        y2 = q2(2);
        z2 = q2(3);

        Eigen::Vector4f qout;
        qout << w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 + y1 * w2 + z1 * x2 - x1 * z2, w1 * z2 + z1 * w2 + x1 * y2 - y1 * x2;
        return qout;
    }
    void make_transforms(/*const Eigen::Matrix4f &T*/)
    {
        RCLCPP_INFO(this->get_logger(), "makin transforms");

        geometry_msgs::msg::TransformStamped t;

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link0";
        t.child_frame_id = "world";

        Eigen::Vector3f p;
        Eigen::Matrix3f R;
        R = T_ME.block(0, 0, 3, 3);

        p = T_ME.block(0, 3, 3, 1);
        // p = R * p;
        // Eigen::Matrix3f RT = R.transpose();
        t.transform.translation.x = p(0);
        t.transform.translation.y = p(1);
        t.transform.translation.z = p(2);
        RCLCPP_INFO(this->get_logger(), "transformp %f %f %f", p(0), p(1), p(2));
        Eigen::Vector4f q = R2q(R);

        t.transform.rotation.x = q(1);
        t.transform.rotation.y = q(2);
        t.transform.rotation.z = q(3);
        t.transform.rotation.w = q(0);
        RCLCPP_INFO(this->get_logger(), "transformq %f %f %f %f", q(1), q(2), q(3), q(0));
        tf_static_broadcaster_->sendTransform(t);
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
    const Eigen::Matrix3f q2R(float w, float x, float y, float z)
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

    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_static_broadcaster_;
    Eigen::Matrix4f T_ME;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MocapFramePublisher>());
    rclcpp::shutdown();
    return 0;
}