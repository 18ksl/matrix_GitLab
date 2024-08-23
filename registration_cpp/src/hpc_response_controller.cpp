// Copyright (c) 2021 Franka Emika GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <registration_cpp/hpc_response_controller.hpp>

#include <cassert>
#include <cmath>
#include <exception>

// #include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
using namespace std::chrono;
namespace franka_registration_controllers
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
        updateJointStates();
        Vector7d q_desired = path[counter];
        auto trajectory_time = this->get_node()->now() - start_time_;

        auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
        const double kAlpha = 0.99;
        dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
        tau_d_calculated =
            k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
        double avg_error = 0;
        for (int j = 0; j < 7; ++j)
        {
            avg_error += q_desired[j] - q_[j];
            if (tau_d_calculated(j) >= max_torque(j))
            {
                tau_d_calculated(j) = max_torque(j) * 0.95;
            }
            command_interfaces_[j].set_value(tau_d_calculated(j));
        }
        avg_error = avg_error / 7;

        // err = path[counter] - q_;
        // derr = (err - err_last);
        // err_last = err;
        // p = k_gains_.cwiseProduct(err);
        // d = d_gains_.cwiseProduct(derr);

        // motorPower = p + d;
        // for (int i = 0; i < 7; i++)
        // {
        //     if (motorPower(i) < -max_torque(i))
        //     {
        //         motorPower(i) = -max_torque(i) * speed_factor;
        //     }
        //     if (motorPower(i) > max_torque(i))
        //     {
        //         motorPower(i) = max_torque(i) * speed_factor;
        //     }
        // }

        for (int i = 0; i < 7; i++)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "desired pos %d: %f", i + 1, err(i));

            command_interfaces_[i].set_value(motorPower(i));
            avg_error += err(i);
            // RCLCPP_INFO(get_node()->get_logger(), "torque %f", motorPower(i));
        }
        if (counter >= path.size() - 1)
        {
            counter--;
        }
        else if (abs(avg_error) <= abs(0.1))
        {
            counter++;
        }
        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        err_last << 0, 0, 0, 0, 0, 0, 0;
        counter = 0;
        // path.push_back(q_goal_);
        search_resp_subscription = get_node()->create_subscription<messages_cpp::msg::Searchresp>(
            "/Search_Response", 10,
            std::bind(&HPCResponseController::searchresp_callback, this, std::placeholders::_1));
        try
        {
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
        arm_id_ = get_node()->get_parameter("arm_id").as_string();
        auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
        auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
        if (k_gains.empty())
        {
            RCLCPP_FATAL(get_node()->get_logger(), "k_gains parameter not set");
            return CallbackReturn::FAILURE;
        }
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

        // // Taken from franka_ros2 example controllers, not our code.
        // auto client = get_node()->create_client<franka_msgs::srv::SetFullCollisionBehavior>(
        //     "service_server/set_full_collision_behavior");
        // auto request = std::make_shared<franka_msgs::srv::SetFullCollisionBehavior::Request>();

        // request->lower_torque_thresholds_nominal = {
        //     25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->upper_torque_thresholds_nominal = {
        //     35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->lower_torque_thresholds_acceleration = {
        //     25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->upper_torque_thresholds_acceleration = {
        //     35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->lower_force_thresholds_nominal = {
        //     30.0, 30.0, 30.0, 25.0, 25.0, 25.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->upper_force_thresholds_nominal = {
        //     40.0, 40.0, 40.0, 35.0, 35.0, 35.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->lower_force_thresholds_acceleration = {
        //     30.0, 30.0, 30.0, 25.0, 25.0, 25.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)
        // request->upper_force_thresholds_acceleration = {
        //     40.0, 40.0, 40.0, 35.0, 35.0, 35.0}; // NOLINT(cppcoreguidelines-avoid-magic-numbers)

        // auto future_result = client->async_send_request(request);
        // future_result.wait_for(1000ms);

        // auto success = future_result.get();
        // if (!success)
        // {
        //     RCLCPP_FATAL(get_node()->get_logger(), "Failed to set default collision behavior.");
        //     return CallbackReturn::ERROR;
        // }
        // else
        // {
        //     RCLCPP_INFO(get_node()->get_logger(), "Default collision behavior set.");
        // }
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn HPCResponseController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        updateJointStates();
        motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);
        start_time_ = this->get_node()->now();
        return CallbackReturn::SUCCESS;
    }

    void HPCResponseController::updateJointStates()
    {
        for (auto i = 0; i < num_joints; ++i)
        {
            const auto &position_interface = state_interfaces_.at(2 * i);
            const auto &velocity_interface = state_interfaces_.at(2 * i + 1);

            assert(position_interface.get_interface_name() == "position");
            assert(velocity_interface.get_interface_name() == "velocity");

            q_(i) = position_interface.get_value();
            dq_(i) = velocity_interface.get_value();
        }
    }

    void HPCResponseController::searchresp_callback(const messages_cpp::msg::Searchresp &msg)
    { // callback function to listen to Search Response topic and get the entire path which is loaded into a global variable
        RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");

        int path_size = msg.path.size();
        path.erase(path.begin(), path.end());

        for (int j = 0; j < path_size; j++)
        {
            Vector7d temp;
            temp << msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6];
            path.push_back(temp);
        }
    }

} // namespace franka_registration_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::HPCResponseController,
                       controller_interface::ControllerInterface)
