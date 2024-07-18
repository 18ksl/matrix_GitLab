#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <fstream>

using namespace std::chrono_literals;

/* This is an old publisher used to publish the transform (from registration process) across the ViconTransform topic. no longer used. */

class TransformPublisher : public rclcpp::Node
{
public:
    TransformPublisher()
        : Node("transform_publisher"), count_(0)
    {
        publisher_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("ViconTransform", 10);
        timer_ = this->create_wall_timer(
            1ms, std::bind(&TransformPublisher::timer_callback, this));

        std::ifstream ReadFile("registrationData.txt");
        std::string text;
        TViconFrame = Eigen::Matrix4f::Zero();

        while (!ReadFile.eof())
        {
            RCLCPP_INFO(this->get_logger(), "getline");

            size_t pos = text.find("TviconFrame = ");
            if (pos != std::string::npos)
            {
                RCLCPP_INFO(this->get_logger(), "found");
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
                TViconFrame(i, j) = value;
            }
            getline(ReadFile, text);
        }

        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", TViconFrame(0, 0), TViconFrame(0, 1), TViconFrame(0, 2), TViconFrame(0, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", TViconFrame(1, 0), TViconFrame(1, 1), TViconFrame(1, 2), TViconFrame(1, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", TViconFrame(2, 0), TViconFrame(2, 1), TViconFrame(2, 2), TViconFrame(2, 3));
        // RCLCPP_INFO(this->get_logger(), "%.5f %.5f %.5f %.5f", TViconFrame(3, 0), TViconFrame(3, 1), TViconFrame(3, 2), TViconFrame(3, 3));
        ReadFile.close();
    }

private:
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
    void timer_callback()
    {
        geometry_msgs::msg::TransformStamped message;
        Eigen::Vector4f q = R2q(TViconFrame.block(0, 0, 3, 3));
        Eigen::Vector4f v(0, 0, 0, 1);

        message.header.frame_id = "world";
        message.child_frame_id = "Vicon Frame";
        message.transform.rotation.x = q(1);
        message.transform.rotation.y = q(2);
        message.transform.rotation.z = q(3);
        message.transform.rotation.w = q(0);
        message.transform.translation.x = TViconFrame(0, 3);
        message.transform.translation.y = TViconFrame(1, 3);
        message.transform.translation.z = TViconFrame(2, 3);
        publisher_->publish(message);
        // RCLCPP_INFO(this->get_logger(), "transform pub %f %f %f", TViconFrame(0, 3), TViconFrame(1, 3), TViconFrame(2, 3));
        // RCLCPP_INFO(this->get_logger(), "transform pub %f %f %f %f", q(1), q(2), q(3), q(0));
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr publisher_;
    size_t count_;
    Eigen::Matrix4f TViconFrame;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TransformPublisher>());
    rclcpp::shutdown();
    return 0;
}
