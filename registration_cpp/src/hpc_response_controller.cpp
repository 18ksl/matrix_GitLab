#include <registration_cpp/hpc_response_controller.hpp>
#include <Eigen/Eigen>
#include <unistd.h>
#include <cassert>
#include <cmath>
#include <exception>
#include <controller_interface/controller_interface.hpp>
#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"

namespace hpc_response_controllers
{

    controller_interface::InterfaceConfiguration
    HPCResponseController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

        for (int i = 1; i <= num_joints; ++i)
        {
            config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/effort");
        }
        return config;
    }

    controller_interface::InterfaceConfiguration
    HPCResponseController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        for (int i = 1; i <= num_joints; ++i)
        {
            config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/position");
            config.names.push_back(arm_id_ + "_joint" + std::to_string(i) + "/velocity");
        }
        return config;
    }

    controller_interface::return_type HPCResponseController::update(
        const rclcpp::Time & /*time*/,
        const rclcpp::Duration & /*period*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "update");

        updateJointStates();

        // auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
        // Vector7d q_desired = motion_generator_output.first;

        Vector7d q_desired = path[counter];

        const double kAlpha = 0.99;
        dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
        tau_d_calculated =
            k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
        double avg_error = 0;
        for (int j = 0; j < 7; ++j)
        {
            avg_error += q_desired[j] - q_[j];
            command_interfaces_[j].set_value(tau_d_calculated(j));
        }
        avg_error = avg_error / 7;
        if (counter == path.size() - 1)
        {
        }
        else if (avg_error <= abs(0.2))
        {
            counter++;
        }

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        RCLCPP_INFO(get_node()->get_logger(), "on_init");

        counter = 0;
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        updateJointStates();
        RCLCPP_INFO(get_node()->get_logger(), "on_init2");

        // path.push_back(q_);
        RCLCPP_INFO(get_node()->get_logger(), "on_init3");

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        try
        {
            auto_declare<bool>("process_finished", false);
            auto_declare<std::string>("arm_id", "panda");
            auto_declare<std::vector<double>>("k_gains", {});
            auto_declare<std::vector<double>>("d_gains", {});
        }
        catch (const std::exception &e)
        {
            fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
            return CallbackReturn::ERROR;
        }
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn HPCResponseController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "on_configure");

        arm_id_ = get_node()->get_parameter("arm_id").as_string();
        auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
        auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
        if (k_gains.size() != static_cast<uint>(num_joints))
        {
            RCLCPP_FATAL(get_node()->get_logger(), "k_gains should be of size %d but is of size %ld",
                         num_joints, k_gains.size());
            return CallbackReturn::FAILURE;
        }
        if (d_gains.empty())
        {
            RCLCPP_FATAL(get_node()->get_logger(), "d_gains parameter not set");
            return CallbackReturn::FAILURE;
        }
        if (d_gains.size() != static_cast<uint>(num_joints))
        {
            RCLCPP_FATAL(get_node()->get_logger(), "d_gains should be of size %d but is of size %ld",
                         num_joints, d_gains.size());
            return CallbackReturn::FAILURE;
        }
        for (int i = 0; i < num_joints; ++i)
        {
            d_gains_(i) = d_gains.at(i);
            k_gains_(i) = k_gains.at(i);
        }
        dq_filtered_.setZero();
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn HPCResponseController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "on_activate");
        updateJointStates();
        return CallbackReturn::SUCCESS;
    }

    void HPCResponseController::updateJointStates()
    {
        RCLCPP_INFO(get_node()->get_logger(), "updateJointStates");

        for (auto i = 0; i < num_joints; ++i)
        {
            RCLCPP_INFO(get_node()->get_logger(), "1");
            const auto &position_interface = state_interfaces_.at(2 * i);
            RCLCPP_INFO(get_node()->get_logger(), "2");
            const auto &velocity_interface = state_interfaces_.at(2 * i + 1);
            RCLCPP_INFO(get_node()->get_logger(), "3");
            assert(position_interface.get_interface_name() == "position");
            RCLCPP_INFO(get_node()->get_logger(), "4");
            assert(velocity_interface.get_interface_name() == "velocity");
            RCLCPP_INFO(get_node()->get_logger(), "5");
            q_(i) = position_interface.get_value();
            RCLCPP_INFO(get_node()->get_logger(), "6");
            dq_(i) = velocity_interface.get_value();
        }
    }
    void HPCResponseController::searchresp_callback(const messages_cpp::msg::Searchresp &msg)
    { // callback function to listen to Search Response topic and get the entire path which is loaded into a global variable
        RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");

        auto path_size = msg.path.size();
        path.erase(path.begin(), path.end());

        for (int j = 0; j < path_size; j++)
        {
            // path.push_back(msg.path[j]);
            path.push_back((Vector7d){msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6]});
        }
    }
}
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(hpc_response_controllers::HPCResponseController,
                       controller_interface::ControllerInterface)
