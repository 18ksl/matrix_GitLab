#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <Eigen/Eigen>
#include "motion_generator.hpp"
#include <messages_cpp/msg/searchresp.hpp>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_registration_controllers
{
    class HPCResponseController : public controller_interface::ControllerInterface
    {
    public:
        using Vector7d = Eigen::Matrix<double, 7, 1>;
        [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
            const override;
        [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
            const override;
        controller_interface::return_type update(const rclcpp::Time &time,
                                                 const rclcpp::Duration &period) override;
        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    private:
        std::string arm_id_;
        const int num_joints = 7;
        Vector7d q_;
        Vector7d q_goal_;
        Vector7d dq_;
        Vector7d dq_filtered_;
        Vector7d k_gains_;
        Vector7d d_gains_;
        Vector7d tau_d_calculated;
        rclcpp::Time start_time_;
        double speed_factor = 0.95;
        std::unique_ptr<MotionGenerator> motion_generator_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::string target_frame_;
        void updateJointStates();
        rclcpp::Subscription<messages_cpp::msg::Searchresp>::SharedPtr search_resp_subscription;
        std::vector<Vector7d> path;
        bool motion_set = true;
        int counter = 0; // counter for element of path
        int path_size = 0;
        void searchresp_callback(const messages_cpp::msg::Searchresp &msg);
        Vector7d max_torque = {87, 87, 87, 87, 12, 12, 12};
        Vector7d max_vel = {2.1750, 2.1750, 2.1750, 2.1750, 2.6100, 2.6100, 2.6100};
        Vector7d err, derr, err_last, motorPower, p, d;
    };

}
