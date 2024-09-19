#include <memory>
#include <Eigen/Eigen>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
using std::placeholders::_1;
using Vector7d = Eigen::Matrix<double, 7, 1>;
class MinimalSubscriber : public rclcpp::Node
{
public:
    MinimalSubscriber()
        : Node("minimal_subscriber")
    {
        subscription_ = this->create_subscription<std_msgs::msg::String>(
            "topic", 10, std::bind(&MinimalSubscriber::topic_callback, this, _1));

        // Initial State

        x_init << -100, 0, -50, 0, 0, 0, 1;
    }

private:
    void topic_callback(const std_msgs::msg::String &msg) const
    {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg.data.c_str());

        // a priori
        // Predict
        F << 1,0,0,T

    }
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
    Vector7d x_init;
    Eigen::Matrix
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MinimalSubscriber>());
    rclcpp::shutdown();
    return 0;
}