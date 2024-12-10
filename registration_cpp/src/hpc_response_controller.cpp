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

using namespace ruckig;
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
        updateJointStates(); // get new joint positions and velocities and store in q_ and dq_
        // Add height check before processing new target
        // if (current_buf.counter < current_buf.size && current_buf.flag)
        // {
        //     Vector7d target_pos = current_buf.path.at(current_buf.counter);
        //     RCLCPP_INFO(get_node()->get_logger(), "target: %0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f", target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6));

        //     // Check if target position is safe
        //     // if (!is_height_safe(target_pos))
        //     // {
        //     //     // RCLCPP_ERROR(get_node()->get_logger(), "Target position below minimum height! Stopping movement.");
        //     //     // return controller_interface::return_type::ERROR;
        //     // }
        // }
        auto trajectory_time = this->get_node()->now() - start_time_; // calculate current time since trajectory started
        // Create dummy variable
        Vector7d target_pos;
        RCLCPP_INFO(get_node()->get_logger(), "Current buffer counter: %d, Current buffer size: %d", current_buf.counter, current_buf.size);
        // if there are more positions to move to, and there is a new position set...
        if ((current_buf.counter < current_buf.size) && (current_buf.flag))
        {
            // RCLCPP_INFO(get_node()->get_logger(), "SETTING TARGET POSITION");
            target_pos = (Vector7d)(current_buf.path.at(current_buf.counter));

            current_buf.flag = false;

            // Set ruckig inputs
            input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
            input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};

            // assume current acceleration is 0
            input.current_acceleration = {0, 0, 0, 0, 0, 0, 0};
            // set target position
            input.target_position = {target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6)};

            // select target velocity to be a fraction of velocity limit
            if (current_buf.counter < current_buf.size)
            {
                //     // RCLCPP_INFO(get_node()->get_logger(), "current_buf.counter NOT == PATH SIZE");

                input.target_velocity = {intermediate_factor * vel_limits[0], intermediate_factor * vel_limits[1], intermediate_factor * vel_limits[2], intermediate_factor * vel_limits[3], intermediate_factor * vel_limits[4], intermediate_factor * vel_limits[5], intermediate_factor * vel_limits[6]};
                input.target_acceleration = {intermediate_factor * accel_limits[0], intermediate_factor * accel_limits[1], intermediate_factor * accel_limits[2], intermediate_factor * accel_limits[3], intermediate_factor * accel_limits[4], intermediate_factor * accel_limits[5], intermediate_factor * accel_limits[6]};
            }
            else
            // (current_buf.counter == current_buf.size)
            {
                // RCLCPP_INFO(get_node()->get_logger(), "current_buf.counter == PATH SIZE");

                input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
                // set target acceleration at point to be 0
                input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};
            }
            // set maximums
            input.max_velocity = vel_limits;
            input.max_acceleration = accel_limits;
            input.max_jerk = jerk_limits;
        }

        if ((this->otg->update(input, output) == Result::Finished))
        {
            // RCLCPP_INFO(get_node()->get_logger(), "Finished");
            Eigen::Map<Vector7d> eigen_new_position(output.new_position.data());
            Eigen::Map<Vector7d> eigen_new_velocity(output.new_velocity.data());

            tau_d_calculated =
                k_gains_.cwiseProduct(eigen_new_position - q_) + d_gains_.cwiseProduct(eigen_new_velocity - dq_);

            for (int i = 0; i < 7; ++i)
            {
                // RCLCPP_INFO(get_node()->get_logger(), "%d | p:%0.5f v:%0.5f tau:%0.5f", i + 1, eigen_new_position(i), eigen_new_velocity(i), tau_d_calculated(i));

                // if (abs(tau_d_calculated(i)) >= torque_limits.at(i))
                // {
                //     throw std::runtime_error("WAY too much torque");
                // }
                // else
                // {
                command_interfaces_[i].set_value(tau_d_calculated(i));
                // }
            }
        }

        else if (this->otg->update(input, output) == Result::Working)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "                 WORKING");

            Eigen::Map<Vector7d> eigen_new_position(output.new_position.data());
            Eigen::Map<Vector7d> eigen_new_velocity(output.new_velocity.data());

            tau_d_calculated =
                k_gains_.cwiseProduct(eigen_new_position - q_) + d_gains_.cwiseProduct(eigen_new_velocity - dq_);

            for (int i = 0; i < 7; ++i)
            {
                // RCLCPP_INFO(get_node()->get_logger(), "%d | p:%0.5f v:%0.5f tau:%0.5f", i + 1, eigen_new_position(i), eigen_new_velocity(i), tau_d_calculated(i));

                // if (abs(tau_d_calculated(i)) >= torque_limits.at(i))
                // {
                //     throw std::runtime_error("WAY too much torque");
                // }
                // else
                // {
                command_interfaces_[i].set_value(tau_d_calculated(i));
                // }
            }

            if (current_buf.counter < current_buf.size)
            {
                RCLCPP_INFO(get_node()->get_logger(), "     INCREMENTED");

                current_buf.counter++;
                current_buf.flag = true;
                start_time_ = this->get_node()->now();
            }

            output.pass_to_input(input);
        }

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        q_goal_ = q_;
        current_buf.counter = 0;

        // initialize buffers
        current_buf.size = 0;
        previous_buf.size = 0;

        current_buf.flag = false;
        previous_buf.flag = false;

        current_buf.counter = 0;
        previous_buf.counter = 0;

        search_resp_subscription = get_node()->create_subscription<matrix_msgs::msg::Searchresp>(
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
        this->otg = std::make_unique<ruckig::Ruckig<7>>(0.001);
        return CallbackReturn::SUCCESS;
    }

    CallbackReturn HPCResponseController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        updateJointStates();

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

    void HPCResponseController::searchresp_callback(const matrix_msgs::msg::Searchresp &msg)
    { // callback function to listen to Search Response topic and get the entire path which is loaded into a global variable

        current_buf.size = msg.path.size();
        RCLCPP_INFO(get_node()->get_logger(), "next size is %d", current_buf.size);

        if (is_new_path(current_buf.path, previous_buf.path, current_buf.size, previous_buf.size))
        {
            // RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");
            std::swap(previous_buf.path, current_buf.path);
            previous_buf.size = current_buf.size;

            // (current_buf.size <= 2) ? path.erase(path.begin(), path.end()) : path.erase(path.begin(), path.end() - 1);
            current_buf.path.clear();
            current_buf.path.resize(current_buf.size);
            for (int j = 0; j < current_buf.size; j++)
            {
                // temp << msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6];
                for (int k = 0; k < 7; k++)
                {
                    current_buf.path[j](k) = (isnan(msg.path[j].q[k])) ? 0 : msg.path[j].q[k];
                }
                // RCLCPP_INFO(get_node()->get_logger(), "target is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));

                // path.push_back(temp);
            }
            current_buf.counter = 0;
            start_time_ = this->get_node()->now();
            // RCLCPP_INFO(get_node()->get_logger(), "current_buf.flag true");
            current_buf.flag = true;
        }
    }
    bool HPCResponseController::is_new_path(std::vector<Vector7d> &path1, std::vector<Vector7d> &path2, int size1, int size2)
    {
        if (path2.empty())
        {
            return true;
        }
        else if (size1 != size2)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "is_new_path");
            return true;
        }
        for (int i = 0; i < size1; ++i)
        {

            if (!path1[i].isApprox(path2[i]))
            {
                return true;
            }
        }
        // RCLCPP_INFO(get_node()->get_logger(), "is_NOT_new_path");

        return false;
    }
    double HPCResponseController::q_diff(const Vector7d &v1, const Vector7d &v2)
    {
        double sum = 0;

        for (int i = 0; i < 7; i++)
        {
            sum += abs(v1(i) - v2(i));
        }
        // RCLCPP_INFO(get_node()->get_logger(), "sum : %f", sum);

        return sum / 7;
    }
}

// namespace franka_registration_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::HPCResponseController,
                       controller_interface::ControllerInterface)
