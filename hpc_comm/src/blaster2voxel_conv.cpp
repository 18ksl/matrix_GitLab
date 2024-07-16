#include <iostream>
#include <Eigen/Eigen>
#include "hpc_comm/amanatidesWooAlgorithm.h"
#include <vector>
#include "hpc_comm/Ray.h"
#include "hpc_comm/Grid3D.h"
#include "messages_cpp/msg/objectros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <string>
#include "constants.hpp"

using namespace std;

class Blaster2Voxel_Converter : public rclcpp::Node
{
public:
    // Eigen::Vector3f min_bound;
    // Eigen::Vector3f max_bound;
    // std::vector<bool> accessed[1010100];
    bool accessed[1000000];
    Blaster2Voxel_Converter()
        : Node("b2v_converter")
    {
        // static tf2 ros2 transform to broadcast start and end of grid as transforms (used for visualization in rviz)
        tf_stat_bcr_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

        // tf2 buffer required for operation
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());

        // tf2 listener to retrieve transforms
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Create subscriber that retrieves blaster position and orientation from topic
        blaster_sub = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 10, std::bind(&Blaster2Voxel_Converter::blaster_callback, this, std::placeholders::_1));

        // minimum and maximum coords of the grid
        // min_bound << 0, 0, 0;
        // max_bound << SIZE_X, SIZE_Y, SIZE_Z;

        // set grid to true to assume all spots are initially valid
        memset(accessed, 1, 1000000 * sizeof(*accessed));

        // run transform initializer
        this->transform_init();

        // Initialize timer at 1kHz
        timer_ = this->create_wall_timer(
        1ms, std::bind(&Blaster2Voxel_Converter::timer_callback, this));
    }

private:
    // transform function to create grid start and end positions (for visualization in rviz)
    void transform_init()
    {
        // declaration of transform "struct" msg to store attributes
        geometry_msgs::msg::TransformStamped t;

        //////// broadcast start of grid
        // assign various data to transform
        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link0";
        t.child_frame_id = "grid_start";

        t.transform.translation.x = -(float)SIZE_X / 100; // divided by 100 to convert from cm to metres
        t.transform.translation.y = (float)SIZE_Y / 100;
        t.transform.translation.z = -(float)SIZE_Z / 100;

        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = -0.7071068;
        t.transform.rotation.w = 0.7071068;

        // broadcast transform to ros2
        tf_stat_bcr_->sendTransform(t);

        //////// broadcast end of grid

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link0";
        t.child_frame_id = "grid_end";

        // RCLCPP_INFO(this->get_logger(), "max_bound %f", max_bound(0));

        t.transform.translation.x = (float)SIZE_X / 100; // divided by 100 to convert from cm to metres
        t.transform.translation.y = -(float)SIZE_Y / 100;
        t.transform.translation.z = (float)SIZE_Z / 100;

        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = -0.7071068;
        t.transform.rotation.w = 0.7071068;

        // broadcast transform to ros2
        tf_stat_bcr_->sendTransform(t);
        RCLCPP_INFO(this->get_logger(), "transform set");
    }
    // function for multipling quaternion by vector
    const Eigen::Vector3f qv(float x, float y, float z, float w, const Eigen::Vector3f &vin)
    {
        Eigen::Vector3f vout, q, a, b;
        q << x, y, z;
        a = q.cross(vin);
        a = a + w * vin;
        b = q.cross(a);
        vout = vin + 2 * b;
        return vout;
    }
    // timer callback function to convert blaster ray to voxels
    void timer_callback()
    {
        std::string msg;

        geometry_msgs::msg::TransformStamped t;

        // Get transform from blaster to base of robot
        // Since grid is centered at robot base, the blaster position and orientation needs to
        // be transformed to that frame, as opposed to its current frame - the vicon frame/motion
        // capture frame
        try
        {
            t = tf_buffer_->lookupTransform("grid_start", "blaster", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        // assign the transform position and orientation to global variables
        blasterPos << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        // blasterPos = blasterPos * 100; //Conversion from metres to centimetres within the grid
        Eigen::Vector3f v(0, 1, 0);                                                                                         // forward unit vector of blaster
        blasterDir = qv(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w, v); // Orientation

        // Create grid struct for grid search
        Grid3D grid((Eigen::Vector3f){0, 0, 0}, (Eigen::Vector3f){SIZE_X, SIZE_Y, SIZE_Z}, num_x_voxels, num_y_voxels, num_z_voxels);

        // initialize blaster as an infinite ray
        Ray ray(blasterPos, blasterDir);

        // initialize variables to hold time
        std::chrono::high_resolution_clock::time_point start, stop;
        // get current time
        start = std::chrono::high_resolution_clock::now();
        // run conversion function
        amanatidesWooAlgorithm(ray, grid, 0.0, 1.0, accessed);
        // get finish time
        stop = std::chrono::high_resolution_clock::now();

        // Eigen::Vector3i test;
        // for (int _ = 0; _ < 1010100; _++)
        // {
        //     if (accessed[_] == false)
        //     {
        //         test = to3D(_);
        //         RCLCPP_INFO(this->get_logger(), "test: %d %d %d \n", test(0), test(1), test(2));
        //     }
        // }
        // elapsed time = stop - start time to get duration of run
        double time = std::chrono::duration_cast<std::chrono::nanoseconds>(stop - start).count() / 1000.0;
        // Print time to log
        // RCLCPP_INFO(get_logger(), "  Time: %f millisec\n", time);
    }
    // stores blaster information
    void blaster_callback(const messages_cpp::msg::Objectros &msg)
    {
        // // get robot EE and store it
        // if (msg.name == "blaster")
        // {
        //     blasterPos << msg.x, msg.y, msg.z;                  // Position
        //     Eigen::Vector3f v(0, 1, 0);                         // forward unit vector of blaster
        //     blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v); // Orientation
        // }
    }

    const Eigen::Vector3i to3D(int idx)
    {
        int x, y, z;
        z = idx / (SIZE_X * SIZE_Y);
        idx -= (z * SIZE_X * SIZE_Y);
        y = idx / SIZE_X;
        x = idx % SIZE_X;
        Eigen::Vector3i res;
        res << x, y, z;
        return res;
    }
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<messages_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Vector3f blasterPos, blasterDir;
    // maximum voxel dimensions
    // each voxel is 1 cm
    size_t num_x_voxels = 80;
    size_t num_y_voxels = 80;
    size_t num_z_voxels = 80;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Blaster2Voxel_Converter>());
    rclcpp::shutdown();
    return 0;
}
