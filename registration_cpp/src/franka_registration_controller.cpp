#include <registration_cpp/franka_registration_controller.hpp>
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

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace franka_registration_controllers
{

    controller_interface::InterfaceConfiguration
    FrankaRegistrationController::command_interface_configuration() const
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
    FrankaRegistrationController::state_interface_configuration() const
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

    controller_interface::return_type FrankaRegistrationController::update(
        const rclcpp::Time & /*time*/,
        const rclcpp::Duration & /*period*/)
    {

        updateJointStates();
        auto trajectory_time = this->get_node()->now() - start_time_;
        // RCLCPP_INFO(get_node()->get_logger(), std::to_string(trajectory_time.seconds()));
        Vector7d q_pos1_;
        Vector7d q_pos2_;
        Vector7d q_pos3_;

        q_pos1_ << 0.5 * M_PI_4, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        q_pos2_ << -0.5 * M_PI_4, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        q_pos3_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;

        if (motion_set == false)
        {
            switch (reg_pos)
            {
            case 1:

                motion_set = true;
                motion_generator_ = std::make_unique<MotionGenerator>(0.1, q_, q_pos1_);
                q_goal_ = q_pos1_;
                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 1 Set.");

                break;
            case 2:

                motion_set = true;
                motion_generator_ = std::make_unique<MotionGenerator>(0.1, q_, q_pos2_);
                q_goal_ = q_pos2_;
                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 2 Set.");

                break;
            case 3:

                motion_set = true;
                motion_generator_ = std::make_unique<MotionGenerator>(0.1, q_, q_pos3_);
                q_goal_ = q_pos3_;
                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 3 Set.");

                break;
            }
        }

        if (not wait)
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
                RCLCPP_INFO(get_node()->get_logger(), "Motion Finished.");
                motion_generator_ = std::make_unique<MotionGenerator>(0.1, q_, q_goal_);
                const double kAlpha = 0.99;
                dq_filtered_ = (1 - kAlpha) * dq_filtered_ + kAlpha * dq_;
                tau_d_calculated =
                    k_gains_.cwiseProduct(q_desired - q_) + d_gains_.cwiseProduct(-dq_filtered_);
                for (int i = 0; i < 7; ++i)
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
                // motion_set = false;
                wait = true;
                start_time_ = this->get_node()->now(); // reset start time to be the time at which the motion is finished
            }
        }

        else if ((this->get_node()->now() - start_time_) >= rclcpp::Duration::from_seconds(3.0))
        {
            RCLCPP_INFO(get_node()->get_logger(), "Wait complete.");
            for (int i = 0; i < 7; ++i)
            {
                command_interfaces_[i].set_value(tau_d_calculated(i));
            }
            wait = false;
            motion_set = false;
            reg_pos++;
            if (reg_pos >= 4)
            {
                reg_pos = 1;
            }
            // recordTransform();
            start_time_ = this->get_node()->now();
        }
        else if (wait)
        {
            RCLCPP_INFO(get_node()->get_logger(), "Waiting.");
            // auto trajectory_time = this->get_node()->now() - start_time_;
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
            }
            else
            {
                for (int i = 0; i < 7; ++i)
                {
                    command_interfaces_[i].set_value(tau_d_calculated(i));
                }
            }
        }
    }

    CallbackReturn FrankaRegistrationController::on_init()
    {
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        subscribe_to_vicon_topic();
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

    CallbackReturn FrankaRegistrationController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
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

    CallbackReturn FrankaRegistrationController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        updateJointStates();
        // motion_generator_ = std::make_unique<MotionGenerator>(0.2, q_, q_goal_);
        start_time_ = this->get_node()->now();
        return CallbackReturn::SUCCESS;
    }

    void FrankaRegistrationController::updateJointStates()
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
    void FrankaRegistrationController::subscribe_to_vicon_topic()
    {
        // set QoS to transient local to get messages that have already been published
        //(if robot state publisher starts before controller manager)
        // vicon_topic_subscription_ = create_subscription<messages_cpp::msg::Objectros>(
        //     "/ViconSystem", rclcpp::QoS(1).transient_local(),
        //     std::bind(&FrankaRegistrationController::vicon_callback, this, std::placeholders::_1));
        // RCLCPP_INFO(
        //     get_logger(), "Subscribing to '%s' topic for robot description.",
        //     vicon_topic_subscription_->get_topic_name());
    }
    void FrankaRegistrationController::vicon_callback(const messages_cpp::msg::Objectros &robot)
    {
        // RCLCPP_INFO(get_logger(), "Received robot description from topic.");

        // if (robot.name == "FEPEE")
        // {
        //     viconRawData << msg.x, msg.y, msg.z, msg.qx, msg.qy, msg.qz, msg.qw;
        // }
    }
    void FrankaRegistrationController::recordTransform()
    {
        // if (matIdx < N_SAMPLE_POINTS)
        // {
        //     viconData.block(0, matIdx, 3, 1) << viconRawData[0],
        //         viconRawData[1],
        //         viconRawData[2];

        //     tf_buffer_ =
        //         std::make_unique<tf2_ros::Buffer>(this->get_clock());
        //     tf_listener_ =
        //         std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        //     try
        //     {
        //         t = tf_buffer_->lookupTransform(
        //             "panka_link7", "panka_link0",
        //             tf2::TimePointZero);
        //     }
        //     catch (const tf2::TransformException &ex)
        //     {
        //         RCLCPP_INFO(
        //             this->get_logger(), "Could not transform ", ex.what());
        //         return;
        //     }
        //     frankaData.block(0, matIdx, 3, 1) << t.transform.translation.x,t.transform.translation.y,t.transform.translation.z;
        //     // TODO implement calculate transform function to use the data gathered in this record function
        // }
    }
}

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::FrankaRegistrationController,
                       controller_interface::ControllerInterface)
