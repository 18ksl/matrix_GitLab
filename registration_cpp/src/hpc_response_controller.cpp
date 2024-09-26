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

        updateJointStates();
        auto trajectory_time = this->get_node()->now() - start_time_;
        Trajectory<7> trajectory;
        Result result;
        Ruckig<7> otg;
        InputParameter<7> input;

        if (counter < path_size)
        {
            // trajectory = ruckig_gen((Vector7d)(path[counter]));

            // Throw path into ruckig
            input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
            input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};

            Vector7d target_pos;
            target_pos = (Vector7d)(path[counter]);
            input.target_position = {target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6)};
            if (counter == path_size)
            {
                input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
                input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};
            }
            else
            {
                input.target_velocity = {0.2 * vel_limits[0], 0.2 * vel_limits[1], 0.2 * vel_limits[2], 0.2 * vel_limits[3], 0.2 * vel_limits[4], 0.2 * vel_limits[5], 0.2 * vel_limits[6]};
                input.target_acceleration = {0.2 * accel_limits[0], 0.2 * accel_limits[1], 0.2 * accel_limits[2], 0.2 * accel_limits[3], 0.2 * accel_limits[4], 0.2 * accel_limits[5], 0.2 * accel_limits[6]};
            }
            input.max_velocity = vel_limits;
            input.max_acceleration = accel_limits;
            input.max_jerk = jerk_limits;
            input.min_velocity = {-1 * vel_limits[0], -1 * vel_limits[1], -1 * vel_limits[2], -1 * vel_limits[3], -1 * vel_limits[4], -1 * vel_limits[5], -1 * vel_limits[6]};
            input.min_acceleration = {-1 * accel_limits[0], -1 * accel_limits[1], -1 * accel_limits[2], -1 * accel_limits[3], -1 * accel_limits[4], -1 * accel_limits[5], -1 * accel_limits[6]};

            // RCLCPP_INFO(get_node()->get_logger(), "motion_set true");
            // q_desired << (Vector7d)(path[counter]);
            // RCLCPP_INFO(get_node()->get_logger(), "path is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));
            // motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, (Vector7d)(path[counter]));
            // RCLCPP_INFO(get_node()->get_logger(), "oopsie");
        }
        else
        {
            input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
            input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};
            input.current_acceleration = {0, 0, 0, 0, 0, 0, 0};

            input.target_position = {0, 0, 0, 0, 0, 0, 0};
            if (counter == path_size)
            {
                input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
                input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};
            }
            else
            {
                input.target_velocity = {0.2 * vel_limits[0], 0.2 * vel_limits[1], 0.2 * vel_limits[2], 0.2 * vel_limits[3], 0.2 * vel_limits[4], 0.2 * vel_limits[5], 0.2 * vel_limits[6]};
                input.target_acceleration = {0.2 * accel_limits[0], 0.2 * accel_limits[1], 0.2 * accel_limits[2], 0.2 * accel_limits[3], 0.2 * accel_limits[4], 0.2 * accel_limits[5], 0.2 * accel_limits[6]};
            }
            input.max_velocity = vel_limits;
            input.max_acceleration = accel_limits;
            input.max_jerk = jerk_limits;
            input.min_velocity = {-1 * vel_limits[0], -1 * vel_limits[1], -1 * vel_limits[2], -1 * vel_limits[3], -1 * vel_limits[4], -1 * vel_limits[5], -1 * vel_limits[6]};
            input.min_acceleration = {-1 * accel_limits[0], -1 * accel_limits[1], -1 * accel_limits[2], -1 * accel_limits[3], -1 * accel_limits[4], -1 * accel_limits[5], -1 * accel_limits[6]};
        }

        result = otg.calculate(input, trajectory);
        if (result == Result::ErrorInvalidInput)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Invalid input!");
            throw std::runtime_error("Invalid input to Ruckig.");
        }

        double new_time = (double)(this->get_node()->now().seconds());
        std::array<double, 7> new_position, new_velocity, new_acceleration;
        trajectory.at_time(new_time, new_position, new_velocity, new_acceleration);
        Eigen::Map<Vector7d> eigen_new_position(new_position.data());
        Eigen::Map<Vector7d> eigen_new_velocity(new_velocity.data());
        tau_d_calculated =
            k_gains_.cwiseProduct(eigen_new_position) + d_gains_.cwiseProduct(eigen_new_velocity);
        for (int i = 0; i < 7; ++i)
        {
            command_interfaces_[i].set_value(speed_factor * tau_d_calculated(i));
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
        if ((q_diff(eigen_new_position, q_) <= 0.1) && (counter < path_size)) // Old controller to test pd gains
        {
            // RCLCPP_INFO(get_node()->get_logger(), "continuing");
            counter++;
            start_time_ = this->get_node()->now();
        }

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        // updateJointStates();
        // q_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        // dq_ << 0, 0, 0, 0, 0, 0, 0;
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        counter = 0;
        prev_path.push_back(q_goal_);
        // ruckig_gen(q_);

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

        return CallbackReturn::SUCCESS;
    }

    CallbackReturn HPCResponseController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        // updateJointStates();
        // RCLCPP_DEBUG(get_node()->get_logger(), "UPDATED JOINT STATES ON INITIALIZATION");

        start_time_ = this->get_node()->now();
        return CallbackReturn::SUCCESS;
    }

    void HPCResponseController::updateJointStates()
    {
        RCLCPP_DEBUG(get_node()->get_logger(), "UPDATE!");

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

        path_size = msg.path.size();

        if (is_new_path(path, prev_path, path_size, prev_path_size))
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
                }
                // RCLCPP_INFO(get_node()->get_logger(), "target is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));

                path.push_back(temp);
            }

            counter = 0;
            start_time_ = this->get_node()->now();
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
    // Trajectory<7> HPCResponseController::ruckig_gen(const Vector7d &target_pos)
    // {
    //     // Throw path into ruckig
    //     InputParameter<7> input;
    //     input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
    //     input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};

    //     input.target_position = {target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6)};
    //     if (counter == path_size)
    //     {
    //         input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
    //         input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};
    //     }
    //     else
    //     {
    //         input.target_velocity = {0.2 * vel_limits[0], 0.2 * vel_limits[1], 0.2 * vel_limits[2], 0.2 * vel_limits[3], 0.2 * vel_limits[4], 0.2 * vel_limits[5], 0.2 * vel_limits[6]};
    //         input.target_acceleration = {0.2 * accel_limits[0], 0.2 * accel_limits[1], 0.2 * accel_limits[2], 0.2 * accel_limits[3], 0.2 * accel_limits[4], 0.2 * accel_limits[5], 0.2 * accel_limits[6]};
    //     }
    //     input.max_velocity = vel_limits;
    //     input.max_acceleration = accel_limits;
    //     input.max_jerk = jerk_limits;
    //     input.min_velocity = {-1 * vel_limits[0], -1 * vel_limits[1], -1 * vel_limits[2], -1 * vel_limits[3], -1 * vel_limits[4], -1 * vel_limits[5], -1 * vel_limits[6]};
    //     input.min_acceleration = {-1 * accel_limits[0], -1 * accel_limits[1], -1 * accel_limits[2], -1 * accel_limits[3], -1 * accel_limits[4], -1 * accel_limits[5], -1 * accel_limits[6]};

    //     Ruckig<7> otg;
    //     Trajectory<7> trajectory;
    //     Result result = otg.calculate(input, trajectory);
    //     if (result == Result::ErrorInvalidInput)
    //     {
    //         RCLCPP_ERROR(get_node()->get_logger(), "Invalid input!");
    //         throw std::runtime_error("Invalid input to Ruckig.");
    //     }
    //     return trajectory;
    // }
}

// namespace franka_registration_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::HPCResponseController,
                       controller_interface::ControllerInterface)
