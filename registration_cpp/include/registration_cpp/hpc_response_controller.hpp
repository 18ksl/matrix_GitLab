#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <Eigen/Eigen>
#include "motion_generator.hpp"
#include <messages_cpp/msg/searchresp.hpp>
// #include <franka_msgs/srv/set_full_collision_behavior.hpp>

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"
#include <iostream>
#include <ruckig/ruckig.hpp>
using namespace ruckig;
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
        Vector7d q_desired;
        Vector7d q_goal_;
        Vector7d dq_;
        Vector7d ddq_;
        // Vector7d dq_filtered_;
        Vector7d k_gains_;
        Vector7d d_gains_;
        Vector7d tau_d_calculated;
        rclcpp::Time start_time_;
        double speed_factor = 0.02;
        // std::unique_ptr<MotionGenerator> motion_generator_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        // std::string target_frame_;
        void updateJointStates();
        rclcpp::Subscription<messages_cpp::msg::Searchresp>::SharedPtr search_resp_subscription;
        std::vector<Vector7d> path;
        std::vector<Vector7d> prev_path;
        bool motion_set = false;
        int counter = 0; // counter for element of path
        int path_size = 0;
        int prev_path_size = 0;
        void searchresp_callback(const messages_cpp::msg::Searchresp &msg);
        double q_diff(const Vector7d &v1, const Vector7d &v2);
        bool is_new_path(std::vector<Vector7d> &path1, std::vector<Vector7d> &path2, int size1, int size2);
        const std::array<double, 7> pos_position_limits = {2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973};
        const std::array<double, 7> neg_position_limits = {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973};
        const std::array<double, 7> vel_limits = {0.95 * 2.1750, 0.95 * 2.1750, 0.95 * 2.1750, 0.95 * 2.1750, 0.95 * 2.6100, 0.95 * 2.6100, 0.95 * 2.6100};
        const std::array<double, 7> accel_limits = {15, 7.5, 10, 12.5, 15, 20, 20};
        const std::array<double, 7> jerk_limits = {7500, 3750, 5000, 6250, 7500, 10000, 10000};
        const std::array<double, 7> torque_limits = {87, 87, 87, 87, 12, 12, 12};
        // ruckig::Trajectory<7> trajectory;
        // ruckig::Trajectory<7> ruckig_gen(const Vector7d &target_pos);
        OutputParameter<7> output;
        InputParameter<7> input;
        // Ruckig<7> otg;
        Vector7d previous_output;
        Vector7d new_input;
    };
}
