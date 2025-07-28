#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "hpc_comm/constants.hpp"
extern "C"
{
#include "libcomm/defs/coordinates.h"
#include "libcomm/defs/definitions.h"
unsigned int inArm(struct pose *pPose);
}
#include "collision.h"
using namespace std::chrono_literals;

typedef Eigen::Matrix<double, 2, 1> Vector2f;
class HPCCollisionDetection : public rclcpp::Node
{
public:
    HPCCollisionDetection()
        : Node("hpc_collision_detection")
    {
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Subscribe to Pico status instead of using a timer
        pico_sub = this->create_subscription<std_msgs::msg::Bool>(
            "pico_status", 1, std::bind(&HPCCollisionDetection::pico_callback, this, std::placeholders::_1));

        blaster_sub = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&HPCCollisionDetection::blaster_callback, this, std::placeholders::_1));

        col_pub = this->create_publisher<matrix_msgs::msg::Searchreq>("Search_Request", 1);
    }

private:
    // New callback for Pico status messages
    void pico_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data) {
            check_collisions();
        }
    }

    void check_collisions()
    {
        geometry_msgs::msg::TransformStamped t;


        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                return false;
            }
        };

        // Create a search request message with the desired start and target position of the end effector
        // Set up start and target positions for request
        auto set_request_positions = [&]()
        {
            request.start.position.x = t.transform.translation.x * 100;
            request.start.position.y = t.transform.translation.y * 100;
            request.start.position.z = t.transform.translation.z * 100;

            request.target.position.x = t.transform.translation.x * 100;
            request.target.position.y = t.transform.translation.y * 100;
            request.target.position.z = t.transform.translation.z * 100;

            request.start.orientation.x = t.transform.rotation.x;
            request.start.orientation.y = t.transform.rotation.y;
            request.start.orientation.z = t.transform.rotation.z;
            request.start.orientation.w = t.transform.rotation.w;

            request.target.orientation.x = t.transform.rotation.x;
            request.target.orientation.y = t.transform.rotation.y;
            request.target.orientation.z = t.transform.rotation.z;
            request.target.orientation.w = t.transform.rotation.w;
            // // RCLCPP_INFO(this->get_logger(), "start: %0.3f %0.3f %0.3f", request.start.position.x, request.start.position.y, request.start.position.z);
        };
        // RCLCPP_INFO(this->get_logger(), "request position %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);

        // Get end effector location (panda_link8)
        if (!lookup_transform("panda_link0", "panda_link8"))
            return;

        set_request_positions();
        // Set pose struct also convert to cm
        struct pose pPose;
        // Base link is fixed
        pPose.splines[0] = (vector_t){0, 0, 33.3};

        // Links we want to get transforms for
        const char* links[] = {"panda_link3", "panda_link4", "panda_link5", "panda_link7", "panda_link8"};
        
        // Get transforms for each link
        for (int i = 0; i < 5; i++) {
            if (!lookup_transform("panda_link0", links[i]))
                return;
            pPose.splines[i+1] = (vector_t){
                t.transform.translation.x * 100,
                t.transform.translation.y * 100,
                t.transform.translation.z * 100
            };
        }

        int n_cols = inArm(&pPose);
        if(n_cols!=0){
            RCLCPP_INFO(this->get_logger(), "Collision detected");
        }

    }
    

    const Eigen::Vector4d R2q(const Eigen::Matrix3d &R)
    {
        double w, x, y, z;

        w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<double>(0)));
        x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<double>(0)));
        y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<double>(0)));
        z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<double>(0)));

        if (R(2, 1) < R(1, 2))
            x = -x;
        if (R(0, 2) < R(2, 0))
            y = -y;
        if (R(1, 0) < R(0, 1))
            z = -z;

        Eigen::Vector4d q;
        q << w, x, y, z;
        return q;
    }
    const Eigen::Matrix3d q2R(double x, double y, double z, double w)
    {
        double n2 = w * w + x * x + y * y + z * z;
        Eigen::Matrix3d R;
        Eigen::Matrix3d r;
        r << -y * y - z * z,
            x * y - w * z,
            x * z + w * y,
            x * y + w * z,
            -x * x - z * z,
            y * z - w * x,
            x * z - w * y,
            y * z + w * x,
            -x * x - y * y;
        R = Eigen::Matrix3d::Identity() + (2 / n2) * r;
        return R;
    }

    void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    {
        // Get the registration transform and store in T
        double x = msg.transform.rotation.x;
        double y = msg.transform.rotation.y;
        double z = msg.transform.rotation.z;
        double w = msg.transform.rotation.w;
        Tq << x, y, z, w;
        Eigen::Matrix3d R = q2R(x, y, z, w);

        x = msg.transform.translation.x;
        y = msg.transform.translation.y;
        z = msg.transform.translation.z;
        Eigen::Vector3d p;
        p << x, y, z;
        T.block(0, 0, 3, 3) = R;
        T.block(0, 3, 3, 1) = p;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;
        // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
    }
    const Eigen::Vector3d qv(double x, double y, double z, double w, const Eigen::Vector3d &vin)
    {
        Eigen::Vector3d vout, q, a, b;
        q << x, y, z;
        a = q.cross(vin);
        a = a + w * vin;
        b = q.cross(a);
        vout = vin + 2 * b;
        return vout;
    }
    void blaster_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        // get robot request and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z;
            Eigen::Vector3d v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr col_pub;

    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4d T;
    Eigen::Vector3d blasterPos, blasterDir;
    Eigen::Vector4d Tq;
    matrix_msgs::msg::Searchreq request;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pico_sub;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HPCCollisionDetection>());
    rclcpp::shutdown();
    return 0;
}