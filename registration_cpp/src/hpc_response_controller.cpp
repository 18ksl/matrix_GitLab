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
#include <algorithm>

// #include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <ruckig/trajectory.hpp>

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

        auto trajectory_time = this->get_node()->now() - start_time_; // calculate current time since trajectory started

        // Determine whether a new waypoint needs to be loaded into the OTG.
        // We only do this when the flag is set (after a new path arrives, or after the
        // previous waypoint has been reached).
        if (current_buf.flag && (current_buf.counter < current_buf.path.size()))
        {
            const Vector7d &target_pos = current_buf.path.at(current_buf.counter);
            // RCLCPP_INFO(get_node()->get_logger(), "Chosen waypoint %zu/%zu: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
            //            current_buf.counter + 1, current_buf.path.size(),
            //            target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6));

            // Populate Ruckig input with the current robot state
            input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
            input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};
            input.current_acceleration = {0, 0, 0, 0, 0, 0, 0};

            // Target state for the new waypoint (stop at the waypoint)
            input.target_position = {target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6)};
            input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
            input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};

            // Limits
            input.max_velocity = vel_limits;
            input.max_acceleration = accel_limits;
            input.max_jerk = jerk_limits;

            current_buf.flag = false; // Clear the flag so we don't re-initialise until next waypoint
            start_time_ = this->get_node()->now(); // Reset the timer for this trajectory
        }

        // Call the OTG exactly once per controller cycle and handle the result.
        const auto result = this->otg->update(input, output);

        if (result == Result::Working || result == Result::Finished)
        {
            if(print_start_time){
            auto now = this->get_node()->now();
            auto current_time_ms = now.nanoseconds() / 1000000;
            RCLCPP_INFO(get_node()->get_logger(), "OTG time: %lld", current_time_ms);
            print_start_time=false;
            }
            // Compute control torques based on the new position/velocity provided by Ruckig.
            Eigen::Map<Vector7d> eigen_new_position(output.new_position.data());
            Eigen::Map<Vector7d> eigen_new_velocity(output.new_velocity.data());

            tau_d_calculated =
                k_gains_.cwiseProduct(eigen_new_position - q_) + d_gains_.cwiseProduct(eigen_new_velocity - dq_);

            for (int i = 0; i < 7; ++i)
            {
                command_interfaces_[i].set_value(tau_d_calculated(i));
            }
        }

        // Get the total duration of the current Ruckig trajectory
        double traj_duration = output.trajectory.get_duration();
        double elapsed = trajectory_time.seconds();

        // Debug output for trajectory progress
        if (traj_duration > 0.0) {
            RCLCPP_DEBUG(get_node()->get_logger(), "Trajectory progress: %.3f/%.3f (%.1f%%)", 
                        elapsed, traj_duration, (elapsed/traj_duration)*100.0);
        }

        // For all but the last waypoint, switch to the next when halfway through
        if (result == Result::Working && current_buf.counter < current_buf.path.size())
        {
            if (traj_duration > 0.0 && elapsed > 0.5 * traj_duration) // switch later for smoother movement
            {
                RCLCPP_INFO(get_node()->get_logger(), "Switching to next waypoint (halfway): %zu/%zu", current_buf.counter + 1, current_buf.path.size());
                RCLCPP_INFO(get_node()->get_logger(), "Waypoint %zu: %f %f %f %f %f %f %f", current_buf.counter, current_buf.path[current_buf.counter](0), current_buf.path[current_buf.counter](1), current_buf.path[current_buf.counter](2), current_buf.path[current_buf.counter](3), current_buf.path[current_buf.counter](4), current_buf.path[current_buf.counter](5), current_buf.path[current_buf.counter](6));
                current_buf.counter++;
                current_buf.flag = true;
                start_time_ = this->get_node()->now();
            }
        }

        //counter will now be equal to path.size()

        // Always advance the online generator while it is working
        if (result == Result::Working)
        {
            output.pass_to_input(input);
        }
        // For the last waypoint, only increment when finished
        else if (result == Result::Finished)
        {
            // Once the OTG reports that the current segment has finished we move to the
            // next waypoint.  If that was the last waypoint we announce the end.   

            if(print_waypoint){
                auto now = this->get_node()->now();
                auto current_time_ms = now.nanoseconds() / 1000000;
            RCLCPP_INFO(get_node()->get_logger(), "RUCKIG FINISHED at %lld: %zu: %f %f %f %f %f %f %f", 
                current_time_ms,
                current_buf.counter, 
                current_buf.path[current_buf.counter-1](0), 
                current_buf.path[current_buf.counter-1](1), 
                current_buf.path[current_buf.counter-1](2), 
                current_buf.path[current_buf.counter-1](3), 
                current_buf.path[current_buf.counter-1](4), 
                current_buf.path[current_buf.counter-1](5), 
                current_buf.path[current_buf.counter-1](6));
                print_waypoint=false;
            }
            if (current_buf.counter < current_buf.path.size()) {
                // More way-points left – load the next one on the next cycle.
                // current_buf.counter++;
                // current_buf.flag = true;
                // start_time_ = this->get_node()->now();
                // RCLCPP_INFO(get_node()->get_logger(), "Reached waypoint %zu of %zu", current_buf.counter, current_buf.path.size());
                // RCLCPP_INFO(get_node()->get_logger(), "Waypoint %zu: %f %f %f %f %f %f %f", current_buf.counter, current_buf.path[current_buf.counter](0), current_buf.path[current_buf.counter](1), current_buf.path[current_buf.counter](2), current_buf.path[current_buf.counter](3), current_buf.path[current_buf.counter](4), current_buf.path[current_buf.counter](5), current_buf.path[current_buf.counter](6));
             
            } else {
                // All way-points executed – finished path.
                // RCLCPP_INFO(get_node()->get_logger(), "Reached end of path");
                current_buf.flag = false;
                
                // Counter is already size() so keep it there for clarity
            }
        }

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        q_goal_ = q_;
        current_buf.counter = 0;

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

        // RCLCPP_INFO(get_node()->get_logger(), "next size is %d", msg.path.size());

        // if (is_new_path(current_buf.path, previous_buf.path, msg.path.size(), previous_buf.path.size()))
        {
            print_start_time=true;
            print_waypoint=true;
            current_buf.flag = false;
            // RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");
            std::swap(previous_buf.path, current_buf.path);
            // (current_buf.path.size() <= 2) ? path.erase(path.begin(), path.end()) : path.erase(path.begin(), path.end() - 1);
            current_buf.path.clear();
            current_buf.path.resize(msg.path.size());
            for (int j = 0; j < msg.path.size(); j++)
            {
                // temp << msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6];
                for (int k = 0; k < 7; k++)
                {
                    current_buf.path[j](k) = (isnan(msg.path[j].q[k])) ? 0 : msg.path[j].q[k];
                }
                // RCLCPP_INFO(get_node()->get_logger(), "target is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", current_buf.path[j](0), current_buf.path[j](1), current_buf.path[j](2), current_buf.path[j](3), current_buf.path[j](4), current_buf.path[j](5), current_buf.path[j](6));

                // path.push_back(temp);
            }
            current_buf.counter = 0;
            start_time_ = this->get_node()->now();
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
