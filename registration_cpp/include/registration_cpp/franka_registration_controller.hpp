#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <Eigen/Eigen>
#include "motion_generator.hpp"
#include <ros2_vicon_cpp/msg/objectros.hpp>
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"

#define N_SAMPLE_POINTS 22
typedef Eigen::Matrix<double, 3, N_SAMPLE_POINTS> RegPoints;
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_registration_controllers
{

    class FrankaRegistrationController : public controller_interface::ControllerInterface
    {
    public:
        using Vector7d = Eigen::Matrix<double, 7, 1>;
        [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
            const override;
        [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
            const override;
        controller_interface::return_type update(const rclcpp::Time &time,
                                                 const rclcpp::Duration &period) override;
        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State &previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State &previous_state) override;

    private:
        std::string arm_id_;
        const int num_joints = 7;
        Vector7d q_;
        Vector7d q_goal_;
        Vector7d dq_;
        Vector7d dq_filtered_;
        Vector7d k_gains_;
        Vector7d d_gains_;
        Vector7d tau_d_calculated;
        float speed_factor = 0.2;
        int matIdx = 0;
        RegPoints frankaData;
        RegPoints viconData;
        Eigen::Vector3d viconRawData;
        int reg_pos = 1;
        bool motion_set = false;
        bool wait = false;
        bool transform_calculated = false;
        rclcpp::Time start_time_;
        rclcpp::Time wait_time_;
        std::unique_ptr<MotionGenerator> motion_generator_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
        std::string target_frame_;
        void updateJointStates();
        void subscribe_to_vicon_topic();
        void vicon_callback(const ros2_vicon_cpp::msg::Objectros &msg);
        rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr vicon_topic_subscription_;
        void calculateTransform();
        void recordTransform();
    };

}
