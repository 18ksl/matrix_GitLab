#include <iostream>
#include <Eigen/Eigen>
#include <vector>
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <string>
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "constants.hpp"
#include "libcomm/util/linalg.h"
#include "libcomm/defs/coordinates.h"

using namespace std;

class Blaster2Voxel_Converter : public rclcpp::Node
{
public:
    // Eigen::Vector3f min_bound;
    // Eigen::Vector3f max_bound;
    Blaster2Voxel_Converter()
        : Node("b2v_converter")
    {
        array_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("Blaster_Ray", 10);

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
        // blaster_sub = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
        //     "ViconSystem", 10, std::bind(&Blaster2Voxel_Converter::blaster_callback, this, std::placeholders::_1));

        // Create timer that updates local blaster position and orientation
        // blaster_timer_ = this->create_wall_timer(100ms, std::bind(&Blaster2Voxel_Converter::blaster_callback, this));

        // minimum and maximum coords of the grid
        // min_bound << 0, 0, 0;
        // max_bound << SIZE_X, SIZE_Y, SIZE_Z;

        // run transform initializer
        // this->transform_init();

        // Initialize timer at 1kHz
        timer_ = this->create_wall_timer(
            100ms, std::bind(&Blaster2Voxel_Converter::timer_callback, this));
    }

private:
    // transform function to create grid start and end positions (for visualization in rviz)
    // void transform_init()
    // {
    //     // declaration of transform "struct" msg to store attributes
    //     geometry_msgs::msg::TransformStamped t;

    //     //////// broadcast start of grid
    //     // assign various data to transform
    //     t.header.stamp = this->get_clock()->now();
    //     t.header.frame_id = "panda_link0";
    //     t.child_frame_id = "grid_start";

    //     t.transform.translation.x = -(float)SIZE_X / 100; // divided by 100 to convert from cm to metres
    //     t.transform.translation.y = (float)SIZE_Y / 100;
    //     t.transform.translation.z = -(float)SIZE_Z / 100;

    //     t.transform.rotation.x = 0;
    //     t.transform.rotation.y = 0;
    //     t.transform.rotation.z = -0.7071068;
    //     t.transform.rotation.w = 0.7071068;

    //     // broadcast transform to ros2
    //     tf_stat_bcr_->sendTransform(t);

    //     //////// broadcast end of grid

    //     t.header.stamp = this->get_clock()->now();
    //     t.header.frame_id = "panda_link0";
    //     t.child_frame_id = "grid_end";

    //     // RCLCPP_INFO(this->get_logger(), "max_bound %f", max_bound(0));

    //     t.transform.translation.x = (float)SIZE_X / 100; // divided by 100 to convert from cm to metres
    //     t.transform.translation.y = -(float)SIZE_Y / 100;
    //     t.transform.translation.z = (float)SIZE_Z / 100;

    //     t.transform.rotation.x = 0;
    //     t.transform.rotation.y = 0;
    //     t.transform.rotation.z = -0.7071068;
    //     t.transform.rotation.w = 0.7071068;

    //     // broadcast transform to ros2
    //     tf_stat_bcr_->sendTransform(t);
    //     RCLCPP_INFO(this->get_logger(), "transform set");
    // }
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
    void ray_points(vector_t ray_ort, vector_t ray_og, vector_t *ray_vals, unsigned int size)
    {
        for (int i = 0; i < RAY_LEN; i++)
        {
            // ray_vals[i] = vec_add(to_nearest_voxel((vec_mult(i, ray_ort), ray_og)), (vector_t){0.5, 0.5, 0.5});
            ray_vals[i] = vec_add(vec_mult(i, ray_ort), ray_og);

            // ray_vals[i] = round_nearest_half(ray_vals[i]);
        }

        return;
    }

    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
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
            t = tf_buffer_->lookupTransform("panda_link0", "blaster", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        // assign the transform position and orientation to global variables
        ray_origin = (vector_t){t.transform.translation.x * 100, t.transform.translation.y * 100, t.transform.translation.z * 100};
        ray_origin = (vector_t){round(ray_origin.x), round(ray_origin.y), round(ray_origin.z)};
        // blasterPos = blasterPos * 100; //Conversion from metres to centimetres within the grid
        // forward unit vector of blaster
        blasterDir = qv(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w, (Eigen::Vector3f){0, 1, 0}); // Orientation

        blasterDir = blasterDir.normalized();
        ray_orientation = (vector_t){(blasterDir(0)), (blasterDir(1)), (blasterDir(2))};

        // RCLCPP_INFO(get_logger(), "origin: %d %d %d\n\n\n", (int)ray_origin.x, (int)ray_origin.y, (int)ray_origin.z);

        // initialize variables to hold time
        // std::chrono::high_resolution_clock::time_point start, stop;
        // get current time
        // start = std::chrono::high_resolution_clock::now();
        // run conversion function

        ray_points(ray_orientation, ray_origin, &ray_values[0], SIZE_X);

        // get finish time
        // stop = std::chrono::high_resolution_clock::now();

        Eigen::Vector3i test;
        visualization_msgs::msg::Marker marker;
        visualization_msgs::msg::MarkerArray list;

        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "blaster", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        test << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;

        // RCLCPP_INFO(this->get_logger(), "transformx %f", t.transform.translation.x);
        // RCLCPP_INFO(this->get_logger(), "transformy %f", t.transform.translation.y);
        // RCLCPP_INFO(this->get_logger(), "transformz %f", t.transform.translation.z);
        int counter = 0;
        for (int i = 0; i < RAY_LEN; i++)
        {

            marker.header.frame_id = "panda_link0";
            marker.id = i + 1;
            marker.header.stamp = this->get_clock()->now();
            marker.type = visualization_msgs::msg::Marker::CUBE;

            marker.scale.x = 0.01;
            marker.scale.y = 0.01;
            marker.scale.z = 0.01;
            marker.color.r = 1.0f;
            marker.color.g = 0.0f;
            marker.color.b = 0.0f;

            marker.color.a = 1.0;

            marker.pose.orientation.x = 0.0;
            marker.pose.orientation.y = 0.0;
            marker.pose.orientation.z = 0.0;
            marker.pose.orientation.w = 1.0;
            vector_t val = to_nearest_voxel(ray_values[i]);
            if (val.x < -SIZE_X / 2 || val.x > SIZE_X / 2 || val.y < -SIZE_Y / 2 || val.y > SIZE_Y / 2 || val.z < 0 || val.z > SIZE_Z)
                continue;
            marker.pose.position.x = val.x / 100; // Convert to meters for markers
            marker.pose.position.y = val.y / 100;
            marker.pose.position.z = val.z / 100;
            list.markers.push_back(marker);
            counter++;
        }
        // constant block
        // counter=0;
        // vector_t val;
        // for (int x = 28; x <= 32; x++)
        // {
        //     for (int y = -5; y <= 5; y++)
        //     {
        //         for (int z = 45; z <= 55; z++)
        //         {
        //             val = (vector_t){(double)x, (double)y, (double)z};
        //             marker.header.frame_id = "panda_link0";
        //             marker.id = counter;
        //             marker.header.stamp = this->get_clock()->now();
        //             marker.type = visualization_msgs::msg::Marker::CUBE;

        //             marker.scale.x = 0.01;
        //             marker.scale.y = 0.01;
        //             marker.scale.z = 0.01;
        //             marker.color.r = 1.0f;
        //             marker.color.g = 0.0f;
        //             marker.color.b = 0.0f;

        //             marker.color.a = 1.0;

        //             marker.pose.orientation.x = 0.0;
        //             marker.pose.orientation.y = 0.0;
        //             marker.pose.orientation.z = 0.0;
        //             marker.pose.orientation.w = 1.0;
        //             marker.pose.position.x = val.x / 100; // Convert to meters for markers
        //             marker.pose.position.y = val.y / 100;
        //             marker.pose.position.z = val.z / 100;
        //             counter++;
        //             list.markers.push_back(marker);
        //         }
        //     }
        // }
        // RCLCPP_INFO(this->get_logger(), "counter: %d", counter);
        // RCLCPP_INFO(this->get_logger(), "50th els[49].y, ray_values[49].z);
        array_pub->publish(list);

        // elapsed time = stop - start time to get duration of run
        // double time = std::chrono::duration_cast<std::chrono::nanoseconds>(stop - start).count() / 1000.0;
        // Print time to log
        // RCLCPP_INFO(get_logger(), "  Time: %f millisec\n", time);
    }
    // stores blaster information
    void blaster_callback()
    {
        geometry_msgs::msg::TransformStamped t;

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
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
    vector_t ray_orientation;
    vector_t ray_origin;
    vector_t ray_values[RAY_LEN]; // 5 metres //= (vector_t *)malloc(sizeof(vector_t) * 138);
    Eigen::Vector3f blasterPos, blasterDir;
    // maximum voxel dimensions
    // each voxel is 1 cm
    size_t num_x_voxels = SIZE_X;
    size_t num_y_voxels = SIZE_Y;
    size_t num_z_voxels = SIZE_Z;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Blaster2Voxel_Converter>());
    rclcpp::shutdown();
    return 0;
}
