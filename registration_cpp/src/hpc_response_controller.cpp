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
        auto trajectory_time = this->get_node()->now() - start_time_;

        // if (motion_set == false)
        // {
        //     switch (position)
        //     {
        //     case 0:

        //         motion_set = true;
        //         q_goal_ = q_pos0_;
        //         motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

        //         start_time_ = this->get_node()->now();
        //         RCLCPP_INFO(get_node()->get_logger(), "Pose 0 Set.");

        //         break;
        //     case 1:

        //         motion_set = true;
        //         q_goal_ = q_pos1_;
        //         motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

        //         start_time_ = this->get_node()->now();
        //         RCLCPP_INFO(get_node()->get_logger(), "Pose 1 Set.");

        //         break;
        //     case 2:

        //         motion_set = true;
        //         q_goal_ = q_pos2_;
        //         motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);
        //         start_time_ = this->get_node()->now();
        //         RCLCPP_INFO(get_node()->get_logger(), "Pose 2 Set.");

        //         break;
        //         // default:

        //         //     motion_set = true;
        //         //     q_goal_ = q_goal_;
        //         //     motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);
        //         //     start_time_ = this->get_node()->now();
        //         //     RCLCPP_INFO(get_node()->get_logger(), "Final Pose.");

        //         //     break;
        //     }
        // }

        if ((counter < path_size) && (!motion_set))
        {
            motion_set = true;

            // RCLCPP_INFO(get_node()->get_logger(), "motion_set true");
            Vector7d temp;
            temp << (Vector7d)(path[counter]);
            // RCLCPP_INFO(get_node()->get_logger(), "path is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));
            motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, (Vector7d)(path[counter]));
            // RCLCPP_INFO(get_node()->get_logger(), "oopsie");
        }
        else if (counter >= path_size)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "motion stalling");

            motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_);
        }

        auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
        Vector7d q_desired = motion_generator_output.first;
        bool finished = motion_generator_output.second;

        const double kAlpha = 0.99;
        dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
        if ((counter < path_size - 1) && (counter > 0))
        {
            dq_desired_ = (Vector7d)(path[counter + 1]) - (Vector7d)(path[counter - 1]);
            dq_desired_ = dq_desired_ / 0.001; // Hz of control loop
        }
        tau_d_calculated =
            k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_) + 0.1 * v_gains_.cwiseProduct(dq_desired_);
        for (int i = 0; i < 7; ++i)
        {
            command_interfaces_[i].set_value(tau_d_calculated(i));
        }
        // RCLCPP_INFO(get_node()->get_logger(), "counter: %d motion_set: %d", counter, motion_set);

        // if ((motion_set) && (counter < path_size - 1) && (counter >= 0) && (q_diff((Vector7d)(path[counter]), q_) <= 0.3))
        // if ((finished) && (counter >= path_size))
        // {
        //     // RCLCPP_INFO(get_node()->get_logger(), "finished");
        //     // motion_set = false;
        //     // start_time_ = this->get_node()->now();
        // }

        // else
        if ((motion_set) && (counter < path_size)) // if ((finished) && (counter < path_size)) // Old controller to test pd gains
        {
            if ((q_diff((Vector7d)(path[counter]), q_) <= 0.5) && (counter < path_size))
            {
                RCLCPP_INFO(get_node()->get_logger(), "continuing");
                counter++;
                motion_set = false;
                start_time_ = this->get_node()->now();
            }
        }

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        counter = 0;
        prev_path.push_back(q_goal_);
        search_resp_subscription = get_node()->create_subscription<messages_cpp::msg::Searchresp>(
            "/Search_Response", 10,
            std::bind(&HPCResponseController::searchresp_callback, this, std::placeholders::_1));
        try
        {
            auto_declare<std::string>("arm_id", "panda");
            auto_declare<std::vector<double>>("k_gains", {});
            auto_declare<std::vector<double>>("d_gains", {});
            auto_declare<std::vector<double>>("v_gains", {});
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
        auto v_gains = get_node()->get_parameter("v_gains").as_double_array();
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

        // I didn't add in checks for v_gains...
        for (int i = 0; i < num_joints; ++i)
        {
            d_gains_(i) = d_gains.at(i);
            k_gains_(i) = k_gains.at(i);
            v_gains_(i) = v_gains.at(i);
        }
        dq_filtered_.setZero();
        dq_desired_.setZero();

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

        auto motion_generator_output = motion_generator_->getDesiredJointPositions(this->get_node()->now() - start_time_);
        bool finished = motion_generator_output.second;
        path_size = msg.path.size();

        if ((finished) && (is_new_path(path, prev_path, path_size, prev_path_size)))
        {
            // RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");
            prev_path = path;
            prev_path_size = path_size;

            // (path_size <= 2) ? path.erase(path.begin(), path.end()) : path.erase(path.begin(), path.end() - 1);
            path.erase(path.begin(), path.end());
            for (int j = 0; j < path_size; j++)
            {
                Vector7d temp;
                // temp << msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6];
                for (int k = 0; k < 7; k++)
                {
                    temp(k) = (isnan(msg.path[j].q[k])) ? 0 : msg.path[j].q[k];

                    if ((k == 1) || (k == 3) || (k == 5))
                        temp(k) = (isnan(msg.path[j].q[k])) ? M_PI_2 : msg.path[j].q[k];
                }
                // RCLCPP_INFO(get_node()->get_logger(), "target is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));

                path.push_back(temp);
            }
            counter = 0;
            start_time_ = this->get_node()->now();
            motion_set = false;
            // RCLCPP_INFO(get_node()->get_logger(), "motion_set false");
        }
    }
    bool HPCResponseController::is_new_path(std::vector<Vector7d> &path1, std::vector<Vector7d> &path2, int size1, int size2)
    {

        if (size1 != size2)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "is_new_path");
            return true;
        }
        for (int i = 0; i < size1; ++i)
        {

            if (!(((Vector7d)(path1[i])).isApprox((Vector7d)(path2[i])))) // path[i].(j) != prev_path[i].(j)
            {
                // RCLCPP_INFO(get_node()->get_logger(), "is_new_path");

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

        return sum;
    }
}
// namespace franka_registration_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::HPCResponseController,
                       controller_interface::ControllerInterface)
