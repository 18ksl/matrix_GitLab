#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <Eigen/Eigen>
#include "motion_generator.hpp"
#include <matrix_msgs/msg/searchresp.hpp>

#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"
#include <iostream>
#include <ruckig/ruckig.hpp>
#include <cmath>
#include <Eigen/Geometry>
using namespace ruckig;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_registration_controllers
{
    class HPCResponseController : public controller_interface::ControllerInterface
    {
    public:
        using Vector7d = Eigen::Matrix<double, 7, 1>;

        typedef struct
        {
            std::vector<Vector7d> path;
            int counter;
            int size;
            bool flag;

        } buffer_t;
        [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
            const override;
        [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
            const override;
        controller_interface::return_type update(const rclcpp::Time &time,
                                                 const rclcpp::Duration &period) override;
        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;
        // Add height limits as class members
        const double MIN_HEIGHT = 0.3; // meters, adjust this value as needed

        // Add method to check height safety
        bool is_height_safe(const Vector7d &target_position)
        {
            // Only check minimum height
            double height = calculate_end_effector_height(target_position);
            const double SAFETY_MARGIN = 0.02;  // 2cm safety margin
            return (height >= (MIN_HEIGHT + SAFETY_MARGIN));
        }

        double calculate_end_effector_height(const Vector7d& joint_positions) {
            // DH parameters for Franka Emika Panda (to panda_link8)
            const double d1 = 0.333;   // Base to joint 1
            const double d3 = 0.316;   // Joint 2 to 3
            const double d5 = 0.384;   // Joint 4 to 5
            const double d7 = 0.107;   // Joint 6 to 7
            const double d8 = 0.103;   // Joint 7 to panda_link8 (end effector)
            const double a4 = 0.0825;  // Joint 3 to 4 x-offset
            const double a5 = -0.0825; // Joint 4 to 5 x-offset
            const double a7 = 0.088;   // Joint 6 to 7 x-offset

            double q2 = joint_positions(1);
            double q3 = joint_positions(2);
            double q4 = joint_positions(3);
            double q5 = joint_positions(4);

            // Calculate z-component using forward kinematics
            double z = d1;  // Start with base height

            // Accumulate z-component through the kinematic chain
            z += -d3 * sin(q2);
            z += d5 * cos(q2 + q3);
            z += d7 * cos(q2 + q3 + q4);
            z += d8 * cos(q2 + q3 + q4 + q5);

            // Add contributions from x-offsets
            z += a4 * sin(q2 + q3);
            z += a5 * sin(q2 + q3 + q4);
            z += a7 * sin(q2 + q3 + q4 + q5);

            return z;
        }

    private:
        std::string arm_id_;
        const int num_joints = 7;
        Vector7d q_;
        Vector7d q_desired;
        Vector7d q_goal_;
        Vector7d dq_;
        Vector7d k_gains_;
        Vector7d d_gains_;
        Vector7d tau_d_calculated;
        rclcpp::Time start_time_;
        double speed_factor = 1.0;
        double intermediate_factor =0.0; //parameter to control the intermediate waypoint speeds
        double vel_factor=0.95;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        void updateJointStates();
        rclcpp::Subscription<matrix_msgs::msg::Searchresp>::SharedPtr search_resp_subscription;
        buffer_t current_buf;
        buffer_t previous_buf;
        std::vector<Vector7d> path;
        std::vector<Vector7d> prev_path;
        void searchresp_callback(const matrix_msgs::msg::Searchresp &msg);
        double q_diff(const Vector7d &v1, const Vector7d &v2);
        bool is_new_path(std::vector<Vector7d> &path1, std::vector<Vector7d> &path2, int size1, int size2);
        const std::array<double, 7> pos_position_limits = {2.7520, 1.6781, 2.7520, -0.0662, 2.7520, 3.5764, 2.7520};
        const std::array<double, 7> neg_position_limits = {-2.7520, -1.6781, -2.7520, -2.9083, -2.7520, -0.0166, -2.7520};
        const std::array<double, 7> vel_limits = { 2.1750 * vel_factor,  2.1750 * vel_factor,  2.1750 * vel_factor,  2.1750 * vel_factor,  2.6100 * vel_factor,  2.6100 * vel_factor,  2.6100 * vel_factor};
        const std::array<double, 7> accel_limits = {15 * speed_factor, 7.5 * speed_factor, 10 * speed_factor, 12.5 * speed_factor, 15 * speed_factor, 20 * speed_factor, 20 * speed_factor};
        const std::array<double, 7> jerk_limits = {7500, 3750, 5000, 6250, 7500, 10000, 10000};
        const std::array<double, 7> torque_limits = {87, 87, 87, 87, 12, 12, 12};
        std::unique_ptr<ruckig::Ruckig<7>> otg;
        OutputParameter<7> output;
        InputParameter<7> input;
    };
}
