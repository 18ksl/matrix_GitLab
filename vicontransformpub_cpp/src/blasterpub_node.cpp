#include "vicontransformpub_cpp/blasterpub.hpp"

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BlasterPublisher>());
    rclcpp::shutdown();
    return 0;
}