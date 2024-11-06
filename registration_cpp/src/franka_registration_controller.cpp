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
#include <fstream>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"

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
        Vector7d q_pos0_, q_pos1_, q_pos2_, q_pos3_, q_pos4_, q_pos5_, q_pos6_, q_pos7_, q_pos8_, q_pos9_, q_pos10_, q_pos11_, q_pos12_, q_pos13_, q_pos14_, q_pos15_, q_pos16_, q_pos17_, q_pos18_, q_pos19_, q_pos20_, q_pos21_;
        q_pos0_ << -0.01, 0.613, 0.015, -1.265, 0, 1.893, 0.772;
        q_pos1_ << 0.4025, 0.6315, 0.0415, -1.283, -0.0255, 1.9255, 1.211;
        q_pos2_ << 0.815, 0.650, 0.068, -1.301, -0.051, 1.958, 1.65;
        q_pos3_ << 0.7325, 0.347, 0.1075, -1.2295, -0.0195, 1.5835, 1.602;
        q_pos4_ << 0.65, 0.044, 0.147, -1.158, 0.012, 1.209, 1.554;
        q_pos5_ << -0.2935, 0.2445, 0.1135, -1.171, -0.0035, 1.4185, 0.5735;
        q_pos6_ << -0.765, 0.345, 0.097, -1.178, -0.011, 1.523, 0.083;
        q_pos7_ << -1.237, 0.445, 0.08, -1.184, -0.019, 1.628, -0.407;
        q_pos8_ << -1.009, -0.3325, 0.0435, -1.552, -0.018, 1.235, -0.21;
        q_pos9_ << -0.781, -1.11, -0.007, -1.92, 0.017, 0.8413, -0.013;
        q_pos10_ << -0.7385, -0.1385, 0.0045, -1.946, 0.0035, 1.834, -0.013;
        q_pos11_ << -0.696, 0.833, 0.016, -1.97, 0.01, 2.827, 0.06;
        q_pos12_ << -1.086, 0.603, -0.7, -1.380, 0.369, 1.889, 0.187;
        q_pos13_ << -1.023, -0.653, -1.360, -2.47, -0.81, 2.053, 0.29;
        q_pos14_ << -1.569, -0.534, -1.727, -2.182, -0.809, 2.086, 0.153;
        q_pos15_ << 0.148, -1.351, -2.053, -1.5, -1.282, 2.12, -0.121;
        q_pos16_ << 0.053, -0.12, -1.135, -2.841, -0.539, 2.797, -0.564;
        q_pos17_ << 0.082, 0.037, 0.552, -2.87, -0.539, 2.949, -0.551;
        q_pos18_ << 0.744, 1.475, 0.0686, -1.411, -0.555, 2.848, -0.76;
        q_pos19_ << 2.523, 1, 0.143, -1.455, 0.278, 2.527, 0.0789;
        q_pos20_ << 2.512, -0.783, 0.295, -2.642, 0.355, 1.901, 0.518;
        q_pos21_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;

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
            case 3:

                motion_set = true;
                q_goal_ = q_pos3_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 3 Set.");

                break;

            case 4:

                motion_set = true;
                q_goal_ = q_pos4_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 4 Set.");

                break;
            case 5:

                motion_set = true;
                q_goal_ = q_pos5_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 5 Set.");

                break;
            case 6:

                motion_set = true;
                q_goal_ = q_pos6_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 6 Set.");

                break;
            case 7:

                motion_set = true;
                q_goal_ = q_pos7_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 7 Set.");

                break;
            case 8:

                motion_set = true;
                q_goal_ = q_pos8_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 8 Set.");

                break;
            case 9:

                motion_set = true;
                q_goal_ = q_pos9_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 9 Set.");

                break;
            case 10:

                motion_set = true;
                q_goal_ = q_pos10_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 10 Set.");

                break;
            case 11:

                motion_set = true;
                q_goal_ = q_pos11_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 11 Set.");

                break;
            case 12:

                motion_set = true;
                q_goal_ = q_pos12_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 12 Set.");

                break;
            case 13:

                motion_set = true;
                q_goal_ = q_pos13_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 13 Set.");

                break;
            case 14:

                motion_set = true;
                q_goal_ = q_pos14_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 14 Set.");

                break;
            case 15:

                motion_set = true;
                q_goal_ = q_pos15_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 15 Set.");

                break;
            case 16:

                motion_set = true;
                q_goal_ = q_pos16_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 16 Set.");

                break;
            case 17:

                motion_set = true;
                q_goal_ = q_pos17_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 17 Set.");

                break;
            case 18:

                motion_set = true;
                q_goal_ = q_pos18_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 18 Set.");

                break;
            case 19:

                motion_set = true;
                q_goal_ = q_pos19_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 19 Set.");

                break;
            case 20:

                motion_set = true;
                q_goal_ = q_pos20_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 20 Set.");

                break;
            case 21:

                motion_set = true;
                q_goal_ = q_pos21_;
                motion_generator_ = std::make_unique<MotionGenerator>(speed_factor, q_, q_goal_);

                start_time_ = this->get_node()->now();
                RCLCPP_INFO(get_node()->get_logger(), "Pose 21 Set.");

                break;
            }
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
                // RCLCPP_INFO(get_node()->get_logger(), "Motion in progress.");
            }
            else
            {
                RCLCPP_INFO(get_node()->get_logger(), "Motion Finished.");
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
            RCLCPP_INFO(get_node()->get_logger(), "Motion paused. Recording values.");
            recordTransform();
            if (matIdx >= N_SAMPLE_POINTS)
            {
                calculateTransform();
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

            // start_time_ = this->get_node()->now();
        }
        else if (wait)
        {
            // RCLCPP_INFO(get_node()->get_logger(), "Waiting.");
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
        return controller_interface::return_type::OK;
    }

    CallbackReturn FrankaRegistrationController::on_init()
    {
        q_goal_ << 0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4;
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_node()->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        viconData = RegPoints::Zero();
        frankaData = RegPoints::Zero();
        // target_frame_ = get_node()->declare_parameter<std::string>("target_frame", "panda_link7");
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
        // (if robot state publisher starts before controller manager)
        vicon_topic_subscription_ = get_node()->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "/ViconSystem", 10,
            std::bind(&FrankaRegistrationController::vicon_callback, this, std::placeholders::_1));
        // Ask Matt about rclcpp::QoS(1).transient_local()
        RCLCPP_INFO(
            get_node()->get_logger(), "Subscribing to '%s' topic for robot description.",
            vicon_topic_subscription_->get_topic_name());
    }
    void FrankaRegistrationController::vicon_callback(const ros2_vicon_cpp::msg::Objectros &robot)
    {
        // RCLCPP_INFO(get_node()->get_logger(), "Received robot description from topic.");
        // RCLCPP_INFO(get_node()->get_logger(), "%s",to_string(robot.name));
        if (robot.name == "Panda")
        {
            viconRawData << robot.x, robot.y, robot.z;
        }
    }
    void FrankaRegistrationController::recordTransform()
    {
        if (matIdx < N_SAMPLE_POINTS)
        {

            viconData.block(0, matIdx, 3, 1) << viconRawData[0],
                viconRawData[1],
                viconRawData[2];

            // RCLCPP_INFO(get_node()->get_logger(), "Got vicon data");
            using namespace std::chrono_literals;
            std::string fromFrameRel = "panda_link7";
            std::string toFrameRel = "panda_link0";
            geometry_msgs::msg::TransformStamped t;

            std::string msg;
            while (!tf_buffer_->canTransform(toFrameRel, fromFrameRel, tf2::TimePointZero, 0ms, &msg) && rclcpp::ok())
            {
            }
            try
            {
                t = tf_buffer_->lookupTransform(toFrameRel, fromFrameRel, tf2::TimePoint(), 0ms);
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_INFO(get_node()->get_logger(), "Could not transform %s to %s: %s",
                            toFrameRel.c_str(), fromFrameRel.c_str(), ex.what());
                return;
            }
            Eigen::Vector3d thing;
            thing << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
            frankaData.block(0, matIdx, 3, 1) << thing[0], thing[1], thing[2];
            RCLCPP_INFO(get_node()->get_logger(), "RECORDED POINT");
            // RCLCPP_INFO(get_node()->get_logger(), "%f %f %f", thing(0), thing(1), thing(2));
            matIdx++;
        }
    }
    void FrankaRegistrationController::calculateTransform()
    {
        if (not transform_calculated)
        {
            RCLCPP_INFO(get_node()->get_logger(), "Calculating calibration matrix...");
            Eigen::Vector3d viconAvgPos, frankaAvgPos;
            viconAvgPos = viconData.rowwise().mean();
            frankaAvgPos = frankaData.rowwise().mean();

            Eigen::Matrix3d H;
            Eigen::Matrix4d TviconFrame;
            TviconFrame = Eigen::Matrix4d::Zero();
            H = Eigen::Matrix3d::Zero();

            Eigen::Vector3d q1, q2;
            for (int i = 0; i < N_SAMPLE_POINTS; i++)
            {
                q1 = viconData.block(0, i, 3, 1) - viconAvgPos;
                q2 = frankaData.block(0, i, 3, 1) - frankaAvgPos;
                H = H + q1 * (q2.transpose());
            }
            Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
            Eigen::Vector3d S = svd.singularValues();
            Eigen::Matrix3d U = svd.matrixU();
            Eigen::Matrix3d V = svd.matrixV();

            Eigen::Matrix3d X = V * U.transpose();
            Eigen::Matrix3d R, D;
            double detX = X.determinant();
            if (fabs(detX - 1) < 0.0001)
            {
                D << 1, 0, 0,
                    0, 1, 0,
                    0, 0, 1;
            }
            else if (fabs(detX + 1) < 0.0001)
            {
                D << 1, 0, 0,
                    0, 1, 0,
                    0, 0, -1;
            }
            else
            {
                RCLCPP_INFO(get_node()->get_logger(), "Error in computing D :(");
            }

            R = V * D * (U.transpose());
            Eigen::Vector3d p = frankaAvgPos - (R * viconAvgPos);
            TviconFrame.block(0, 0, 3, 3) = R;
            TviconFrame.block(0, 3, 3, 1) = p;
            TviconFrame.block(3, 0, 1, 4) << 0, 0, 0, 1;

            RCLCPP_INFO(get_node()->get_logger(), "TviconFrame = ");
            for (int i = 0; i < 4; i++)
            {
                RCLCPP_INFO(get_node()->get_logger(), "%0.4f, %0.4f, %0.4f, %0.4f", TviconFrame(i, 0), TviconFrame(i, 1), TviconFrame(i, 2), TviconFrame(i, 3));
            }

            std::ofstream registrationFile;
            registrationFile.open("registrationData.txt");

            registrationFile << "Franka data:\n";
            for (int i = 0; i < N_SAMPLE_POINTS; i++)
                registrationFile << frankaData.block(0, i, 3, 1).transpose() << "\n";

            registrationFile << "Vicon data:\n";
            for (int i = 0; i < N_SAMPLE_POINTS; i++)
                registrationFile << viconData.block(0, i, 3, 1).transpose() << "\n";

            registrationFile << "\nTviconFrame = \n";
            for (int i = 0; i < 4; i++)
            {
                for (int j = 0; j < 4; j++)
                    registrationFile << TviconFrame(i, j) << " ";

                registrationFile << "\n";
            }
            registrationFile.close();
            transform_calculated = true;
        }
    }
}

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_registration_controllers::FrankaRegistrationController,
                       controller_interface::ControllerInterface)
