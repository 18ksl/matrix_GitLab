#include "rclcpp/rclcpp.hpp"
#include "registration_cpp/srv/recording_srv.hpp"

#include <memory>


void add(const std::shared_ptr<registration_cpp::srv::TransformSS::Request> request,
         std::shared_ptr<registration_cpp::srv::TransformSS::Response> response)
{
  response->sum = request->a + request->b;
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Incoming request\na: %ld"
                                            " b: %ld",
              request->a, request->b);
  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "sending back response: [%ld]", (long int)response->sum);
}
void vicon_callback(const ros2_vicon_cpp::msg::Objectros &msg) const
{
  if (msg.name == "PandaEE")
  {
    vicon_data = msg;
  }
}
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("transform_server");
  vicon_sub_ = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
      "ViconSystem", 10, std::bind(&Recorder::vicon_callback, this, _1));

  rclcpp::Service<registration_cpp::srv::AddTwoInts>::SharedPtr service =
      node->create_service<registration_cpp::srv::AddTwoInts>("add_two_ints", &add);

  RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ready to add two ints.");

  rclcpp::spin(node);
  rclcpp::shutdown();
}

private:
rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr vicon_sub;
ros2_vicon_cpp::Objectros vicon_data;