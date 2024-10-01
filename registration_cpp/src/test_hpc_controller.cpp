#include <registration_cpp/test_hpc_controller.hpp>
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
#include <iostream>

#include <ruckig/ruckig.hpp>

using namespace ruckig;

namespace test_hpc_controllers
{

    controller_interface::InterfaceConfiguration
    TestHPCController::command_interface_configuration() const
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
    TestHPCController::state_interface_configuration() const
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

    controller_interface::return_type TestHPCController::update(
        const rclcpp::Time & /*time*/,
        const rclcpp::Duration & /*period*/)
    {

        updateJointStates();
        auto trajectory_time = this->get_node()->now() - start_time_;
        Vector7d q_pos0_, q_pos1_, q_pos2_, q_pos3_, q_pos4_, q_pos5_, q_pos6_, q_pos7_, q_pos8_, q_pos9_, q_pos10_, q_pos11_, q_pos12_, q_pos13_, q_pos14_, q_pos15_, q_pos16_, q_pos17_, q_pos18_, q_pos19_, q_pos20_, q_pos21_;

        switch (TEST_JOINT_NUM)
        {
        case 1:
            // Test Joint 1
            q_pos0_ << -2.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos1_ << 2.5, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos2_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            break;
        case 2:
            // Test Joint 2
            q_pos0_ << 0, -1.5, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos1_ << 0, M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos2_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            break;
        case 3:
            // Test Joint 3
            q_pos0_ << 0, -M_PI_4, -1.7, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos1_ << 0, -M_PI_4, 1.7, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos2_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            break;
        case 4:
            // Test Joint 4
            q_pos0_ << 0, -M_PI_4, 0, -2.75, 0, M_PI_2, M_PI_4;
            q_pos1_ << 0, -M_PI_4, 0, -M_PI_4, 0, M_PI_2, M_PI_4;
            q_pos2_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
            break;
        case 5:
            // Test Joint 5
            q_pos0_ << 0, -M_PI_4, 0, -3 * M_PI_4, -2.5, M_PI_2, M_PI_4;
            q_pos1_ << 0, -M_PI_4, 0, -3 * M_PI_4, 2.5, M_PI_2, M_PI_4;
            q_pos2_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        }
        if (motion_set == false)
        {
            switch (matIdx)
            {
            case 0:

                motion_set = true;
                q_goal_ = q_pos0_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 0 Set.");

                break;
            case 1:

                motion_set = true;
                q_goal_ = q_pos1_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 1 Set.");

                break;

            case 2:

                motion_set = true;
                q_goal_ = q_pos2_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 2 Set.");

                break;
            }
            matIdx++;
        }
        if (transform_calculated)
        {
            auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
            Vector7d q_desired = motion_generator_output.first;
            const double kAlpha = 0.99;
            dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
            tau_d_calculated =
                k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
            for (int i = 0; i < 7; ++i)
            {
                command_interfaces_[i].set_value(tau_d_calculated(i));
            }
        }
        else if (not wait)
        {
            auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
            Vector7d q_desired = motion_generator_output.first;
            bool finished = motion_generator_output.second;

            if (not finished)
            {
                const double kAlpha = 0.99;
                dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
                tau_d_calculated =
                    k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
                for (int i = 0; i < 7; ++i)
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
                RCLCPP_INFO(get_node()->get_logger(), "Motion in progress.");
            }
            else
            {
                RCLCPP_INFO(get_node()->get_logger(), "Motion Finished. Holding torque constant.");
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);
                const double kAlpha = 0.99;
                dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
                tau_d_calculated =
                    k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
                for (int i = 0; i < 7; ++i)
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
                wait = true;
                start_time_ = this->get_node()->now(); // reset start time to be the time at which the motion is finished
            }
        }
        else if ((this->get_node()->now() - start_time_) >= rclcpp::Duration::from_seconds(1.0))
        {
            RCLCPP_INFO(get_node()->get_logger(), "Wait complete.");
            for (int i = 0; i < 7; ++i)
            {
                command_interfaces_[i].set_value(tau_d_calculated(i));
            }
            wait = false;
            motion_set = false;
            // reg_pos++;
            RCLCPP_INFO(get_node()->get_logger(), "Motion paused.");
            if (matIdx >= N_SAMPLE_POINTS)
            {
                auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
                Vector7d q_desired = motion_generator_output.first;
                bool finished = motion_generator_output.second;

                const double kAlpha = 0.99;
                dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
                tau_d_calculated =
                    k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
                for (int i = 0; i < 7; ++i)
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
            }
        }
        else if (wait)
        {
            RCLCPP_INFO(get_node()->get_logger(), "Waiting.");
            auto motion_generator_output = motion_generator_->getDesiredJointPositions(trajectory_time);
            Vector7d q_desired = motion_generator_output.first;
            bool finished = motion_generator_output.second;

            const double kAlpha = 0.99;
            dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
            tau_d_calculated =
                k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
            for (int i = 0; i < 7; ++i)
            {
                command_interfaces_[i].set_value(tau_d_calculated(i));
                RCLCPP_INFO(get_node()->get_logger(), "Joint %i Vel: %f", i, speeds(i));
            }
        }
        return controller_interface::return_type::OK;
    }

    CallbackReturn TestHPCController::on_init()
    {
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        {
            InputParameter<3> input;
            input.current_position = {0.0, 0.0, 0.5};
            input.current_velocity = {0.0, -2.2, -0.5};
            input.current_acceleration = {0.0, 2.5, -0.5};

            input.target_position = {5.0, -2.0, -3.5};
            input.target_velocity = {0.0, -0.5, -2.0};
            input.target_acceleration = {0.0, 0.0, 0.5};

            input.max_velocity = {3.0, 1.0, 3.0};
            input.max_acceleration = {3.0, 2.0, 1.0};
            input.max_jerk = {4.0, 3.0, 2.0};

            // Set different constraints for negative direction
            input.min_velocity = {-2.0, -0.5, -3.0};
            input.min_acceleration = {-2.0, -2.0, -2.0};

            // We don't need to pass the control rate (cycle time) when using only offline features
            Ruckig<3> otg;
            Trajectory<3> trajectory;

            // Calculate the trajectory in an offline manner (outside of the control loop)
            Result result = otg.calculate(input, trajectory);
            if (result == Result::ErrorInvalidInput)
            {
                std::cout << "Invalid input!" << std::endl;
                return CallbackReturn::ERROR;
            }

            // Get duration of the trajectory
            std::cout << "Trajectory duration: " << trajectory.get_duration() << " [s]." << std::endl;

            double new_time = 1.0;

            // Then, we can calculate the kinematic state at a given time
            std::array<double, 3> new_position, new_velocity, new_acceleration;
            trajectory.at_time(new_time, new_position, new_velocity, new_acceleration);

std::cout << "Position at time " << new_time << " [s]: " << ruckig::join(new_position, new_position.size()) << std::endl;
        }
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

    CallbackReturn TestHPCController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        speeds << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0; // Added to initialize fastest recorded speed to 0;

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

    CallbackReturn TestHPCController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        updateJointStates();
        start_time_ = this->get_node()->now();
        return CallbackReturn::SUCCESS;
    }

    void TestHPCController::updateJointStates()
    {
        for (auto i = 0; i < num_joints; ++i)
        {
            const auto &position_interface = state_interfaces_.at(2 * i);
            const auto &velocity_interface = state_interfaces_.at(2 * i + 1);

            assert(position_interface.get_interface_name() == "position");
            assert(velocity_interface.get_interface_name() == "velocity");

            q_(i) = position_interface.get_value();
            dq_(i) = velocity_interface.get_value();
            if (dq_(i) > speeds(i))
            {
                speeds(i) = dq_(i);
            }
        }
    }
}

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(test_hpc_controllers::TestHPCController,
                       controller_interface::ControllerInterface)
