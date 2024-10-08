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
        // Trajectory<7> trajectory;
        // Result result;
        Ruckig<7> otg(0.001);
        // Create dummy variable
        Vector7d target_pos;
        if ((counter < path_size) && (!motion_set))
        {
            RCLCPP_INFO(get_node()->get_logger(), "SETTING TARGET POSITION");
            // try
            // {
            target_pos = (Vector7d)(path.at(counter));
            RCLCPP_INFO(get_node()->get_logger(), "target: %0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f,%0.3f", target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6));

            //     // throw std::runtime_error("Unable to access path buffer.");
            motion_set = true;
            // }
            // catch (const std::out_of_range &e)
            // {
            //     std::cerr << e.what() << std::endl;
            //     target_pos = q_;
            //     motion_set = false;
            // }

            // Set ruckig inputs
            input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
            input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};
            // assume current acceleration is 0
            input.current_acceleration = {0, 0, 0, 0, 0, 0, 0};
            // for (int i = 0; i < 7; i++)
            // {
            //     RCLCPP_INFO(get_node()->get_logger(), "d_%d: %0.3f | d_f: %0.3f | v_%d: %0.3f | v_f: %0.3f", i, q_(i), target_pos(i), i, dq_(i), speed_factor * vel_limits[i]);
            // }
            // target position comes from the path "buffer"
            input.target_position = {target_pos(0), target_pos(1), target_pos(2), target_pos(3), target_pos(4), target_pos(5), target_pos(6)};
            // select target velocity to be a fraction of velocity limit
            if (counter == path_size)
            {
                RCLCPP_INFO(get_node()->get_logger(), "COUNTER == PATH SIZE");

                input.target_velocity = {0, 0, 0, 0, 0, 0, 0}; //{speed_factor * vel_limits[0], speed_factor * vel_limits[1], speed_factor * vel_limits[2], speed_factor * vel_limits[3], speed_factor * vel_limits[4], speed_factor * vel_limits[5], speed_factor * vel_limits[6]};
                // set target acceleration at point to be 0
                input.target_acceleration = {0, 0, 0, 0, 0, 0, 0}; //{speed_factor * accel_limits[0], speed_factor * accel_limits[1], speed_factor * accel_limits[2], speed_factor * accel_limits[3], speed_factor * accel_limits[4], speed_factor * accel_limits[5], speed_factor * accel_limits[6]};
            }
            else
            {
                RCLCPP_INFO(get_node()->get_logger(), "COUNTER NOT == PATH SIZE");

                input.target_velocity = {speed_factor * vel_limits[0], speed_factor * vel_limits[1], speed_factor * vel_limits[2], speed_factor * vel_limits[3], speed_factor * vel_limits[4], speed_factor * vel_limits[5], speed_factor * vel_limits[6]};
                input.target_acceleration = {speed_factor * accel_limits[0], speed_factor * accel_limits[1], speed_factor * accel_limits[2], speed_factor * accel_limits[3], speed_factor * accel_limits[4], speed_factor * accel_limits[5], speed_factor * accel_limits[6]};
            }
            // set maximums
            input.max_velocity = vel_limits;
            input.max_acceleration = accel_limits;
            input.max_jerk = jerk_limits;
        }
        // else if
        // {
        //     RCLCPP_INFO(get_node()->get_logger(), "else");

        //     input.current_position = {q_(0), q_(1), q_(2), q_(3), q_(4), q_(5), q_(6)};
        //     input.current_velocity = {dq_(0), dq_(1), dq_(2), dq_(3), dq_(4), dq_(5), dq_(6)};
        //     input.current_acceleration = {0, 0, 0, 0, 0, 0, 0};

        //     input.target_position = {q_goal_(0), q_goal_(1), q_goal_(2), q_goal_(3), q_goal_(4), q_goal_(5), q_goal_(6)};
        //     input.target_velocity = {0, 0, 0, 0, 0, 0, 0};
        //     input.target_acceleration = {0, 0, 0, 0, 0, 0, 0};

        //     input.max_velocity = vel_limits;
        //     input.max_acceleration = accel_limits;
        //     input.max_jerk = jerk_limits;
        // }
        // if (otg.update(input, output) == Result::Finished)
        // {
        //     RCLCPP_INFO(get_node()->get_logger(), "FINISHED");
        //     motion_set = false;

        //     counter++;
        // }

        // std::ostringstream oss;
        // oss << "[";
        // for (size_t i = 0; i < input.current_position.size(); ++i)
        // {
        //     oss << input.current_position[i];
        //     if (i != input.current_position.size() - 1)
        //     {
        //         oss << ", "; // Add comma between elements
        //     }
        // }
        // oss << "]";
        // RCLCPP_INFO(rclcpp::get_logger("array_printer"), "%s", oss.str().c_str());

        if (otg.update(input, output) == Result::Working)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "WORKING");

            Eigen::Map<Vector7d> eigen_new_position(output.new_position.data());
            Eigen::Map<Vector7d> eigen_new_velocity(output.new_velocity.data());
            // RCLCPP_INFO(get_node()->get_logger(), "%0.3f | %0.5f %0.5f %0.5f", output.time, output.new_position[0], output.new_position[1], output.new_position[2]);

            output.pass_to_input(input);
            tau_d_calculated =
                k_gains_.cwiseProduct(eigen_new_position - q_) + d_gains_.cwiseProduct(eigen_new_velocity - dq_);

            // for (int i = 0; i < 7; i++)
            // {
            //     RCLCPP_INFO(get_node()->get_logger(), "d_%d: %0.3f | d_f: %0.3f | v_%d: %0.3f | v_f: %0.3f", i, q_(i), output.new_position[i], i, dq_(i), output.new_velocity[i]);
            // }

            for (int i = 0; i < 7; ++i)
            {
                // RCLCPP_INFO(get_node()->get_logger(), "J%d | P Gain %0.5f | D_Gain %0.5f", i + 1, k_gains_(i) * (eigen_new_position(i) - q_(i)), d_gains_(i) * (eigen_new_velocity(i) - dq_(i)));

                // RCLCPP_INFO(get_node()->get_logger(), "joint err %d | sum %0.5f", i + 1, eigen_new_position(i) - q_(i));
                RCLCPP_INFO(get_node()->get_logger(), "joint speed %d |  %0.5f", i + 1, dq_(i));

                // tau_d_calculated(i) *= 0.5;
                // RCLCPP_INFO(get_node()->get_logger(), "cmd %d: %0.3f", i + 1, tau_d_calculated(i));
                // RCLCPP_INFO(get_node()->get_logger(), "cmd %d: err sum %0.5f", i + 1, q_diff(eigen_new_position, q_));

                // RCLCPP_INFO(get_node()->get_logger(), "cmd %d: %0.3f | p_err %0.3f| d_err %0.3f", i + 1, tau_d_calculated(i), eigen_new_position(i) - q_(i), eigen_new_velocity(i) - dq_(i));
                // RCLCPP_INFO(get_node()->get_logger(), "%d | start_pos: %0.3f | goal_pos: %0.3f | v_i: %0.3f | v_f: %0.3f", i, q_(i), eigen_new_position(i), dq_(i), eigen_new_velocity(i));
                if (abs(tau_d_calculated(i)) >= 50)
                {
                    throw std::runtime_error("WAY too much torque");
                }
                else
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
            }
            // RCLCPP_INFO(get_node()->get_logger(), "err sum %0.5f", q_diff(eigen_new_position, q_));
            // RCLCPP_INFO(get_node()->get_logger(), "target_sum sum %0.5f", q_diff(target_pos, q_));

            if ((q_diff(target_pos, q_) <= 0.02) && (counter < path_size)) // Old controller to test pd gains
            {
                // RCLCPP_INFO(get_node()->get_logger(), "COUNTER INCREMENTED");
                counter++;
                motion_set = false;
                start_time_ = this->get_node()->now();
            }
            // else if ((counter >= path_size) && (motion_set))
            // {
            //     // RCLCPP_INFO(get_node()->get_logger(), "set goal to last elem of path");

            //     q_goal_ = (Vector7d)(path[counter]);
            // }

            output.pass_to_input(input);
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

        return controller_interface::return_type::OK;
    }

    CallbackReturn HPCResponseController::on_init()
    {
        // q_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        // dq_ << 0, 0, 0, 0, 0, 0, 0;
        q_goal_ = q_;
        counter = 0;
        // prev_path.push_back(q_goal_);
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

    void HPCResponseController::searchresp_callback(const messages_cpp::msg::Searchresp &msg)
    { // callback function to listen to Search Response topic and get the entire path which is loaded into a global variable

        path_size = msg.path.size();

        if (is_new_path(path, prev_path, path_size, prev_path_size))
        {
            // RCLCPP_INFO(get_node()->get_logger(), "searchresp_callback");
            std::swap(prev_path, path);
            prev_path_size = path_size;

            // (path_size <= 2) ? path.erase(path.begin(), path.end()) : path.erase(path.begin(), path.end() - 1);
            path.clear();
            path.resize(path_size);
            for (int j = 0; j < path_size; j++)
            {
                // temp << msg.path[j].q[0], msg.path[j].q[1], msg.path[j].q[2], msg.path[j].q[3], msg.path[j].q[4], msg.path[j].q[5], msg.path[j].q[6];
                for (int k = 0; k < 7; k++)
                {
                    path[j](k) = (isnan(msg.path[j].q[k])) ? 0 : msg.path[j].q[k];
                }
                // RCLCPP_INFO(get_node()->get_logger(), "target is %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f %0.3f", temp(0), temp(1), temp(2), temp(3), temp(4), temp(5), temp(6));

                // path.push_back(temp);
            }
            motion_set = false;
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

            if (!path1[i].isApprox(path2[i])) // isApprox is already optimized for precision checks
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
    //         input.target_velocity = {speed_factor *vel_limits[0], speed_factor *vel_limits[1], speed_factor *vel_limits[2], speed_factor *vel_limits[3], speed_factor *vel_limits[4], speed_factor *vel_limits[5], speed_factor *vel_limits[6]};
    //         input.target_acceleration = {speed_factor *accel_limits[0], speed_factor *accel_limits[1], speed_factor *accel_limits[2], speed_factor *accel_limits[3], speed_factor *accel_limits[4], speed_factor *accel_limits[5], speed_factor *accel_limits[6]};
    //     }
    //     input.max_velocity = vel_limits;
    //     input.max_acceleration = accel_limits;
    //     input.max_jerk = jerk_limits;
    //     input.min_velocity = {-1 * speed_factor *vel_limits[0], -1 * speed_factor *vel_limits[1], -1 * speed_factor *vel_limits[2], -1 * speed_factor *vel_limits[3], -1 * speed_factor *vel_limits[4], -1 * speed_factor *vel_limits[5], -1 * speed_factor *vel_limits[6]};
    //     input.min_acceleration = {-1 * speed_factor *accel_limits[0], -1 * speed_factor *accel_limits[1], -1 * speed_factor *accel_limits[2], -1 * speed_factor *accel_limits[3], -1 * speed_factor *accel_limits[4], -1 * speed_factor *accel_limits[5], -1 * speed_factor *accel_limits[6]};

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
