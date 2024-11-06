#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <Eigen/Eigen>
#include "motion_generator.hpp"
#include <ros2_vicon_cpp/msg/objectros.hpp>
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"

#define N_SAMPLE_POINTS 3
#define TEST_JOINT_NUM 1

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace test_hpc_controllers
{

    class TestHPCController : public controller_interface::ControllerInterface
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
        Vector7d speeds;
        float speed_factor =1.0;
        int matIdx = 0;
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
    };

}
