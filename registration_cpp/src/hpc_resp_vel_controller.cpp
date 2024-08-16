// Copyright (c) 2017 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
#include <cmath>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "examples_common.h"

/**
 * @example generate_joint_velocity_motion.cpp
 * An example showing how to generate a joint velocity motion.
 *
 * @warning Before executing this example, make sure there is enough space in front of the robot.
 */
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
int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::cerr << "Usage: " << argv[0] << " <robot-hostname>" << std::endl;
        return -1;
    }
    try
    {
        franka::Robot robot(argv[1]);
        setDefaultBehavior(robot);

        // First move the robot to a suitable joint configuration
        std::array<double, 7> q_goal = {{0, -M_PI_4, 0, -3 * M_PI_4, 0, M_PI_2, M_PI_4}};

        auto subscription =
            subscriber_node->create_subscription<messages_cpp::msg::SearchResp>("/Search_Response", 10, searchresp_callback);
        rclcpp::spin(subscriber_node);

        // Set additional parameters always before the control loop, NEVER in the control loop!
        // Set collision behavior.
        robot.setCollisionBehavior(
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}}, {{20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}},
            {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}}, {{20.0, 20.0, 20.0, 25.0, 25.0, 25.0}});

        double time_max = 1.0;
        double omega_max = 1.0;
        double time = 0.0;

        std::array<double, 7> err = {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        std::array<double, 7> err_vel;
        
        robot.control(
            [=, &time](const franka::RobotState &, franka::Duration period) -> franka::JointVelocities
            {
                err = path[counter] - q_;
                derr = (err - err_last);
                err_last = err;
                p = 1 * (err);
                d = 0 * (derr);

                motorPower = p + d;
                for (int i = 0; i < 7; i++)
                {
                    if (motorPower(i) < -max_torque(i))
                    {
                        motorPower(i) = -max_torque(i) * speed_factor;
                    }
                    if (motorPower(i) > max_torque(i))
                    {
                        motorPower(i) = max_torque(i) * speed_factor;
                    }
                }

                time += period.toSec();

                double cycle = std::floor(std::pow(-1.0, (time - std::fmod(time, time_max)) / time_max));
                double omega = cycle * omega_max / 2.0 * (1.0 - std::cos(2.0 * M_PI / time_max * time));

                franka::JointVelocities velocities = {{0.0, 0.0, 0.0, omega, omega, omega, omega}};

                if (time >= 2 * time_max)
                {
                    std::cout << std::endl
                              << "Finished motion, shutting down example" << std::endl;
                    return franka::MotionFinished(velocities);
                }
                return velocities;
            });
    }
    catch (const franka::Exception &e)
    {
        std::cout << e.what() << std::endl;
        return -1;
    }

    return 0;
}
