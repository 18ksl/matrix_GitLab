#include <iostream>
#include <Eigen/Eigen>
#include <vector>
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "matrix_msgs/msg/dartlist.hpp"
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
// #include "libcomm/defs/coordinates.h"

using namespace std;

class Dart2Voxel_Converter : public rclcpp::Node
{
public:
    // Eigen::Vector3f min_bound;
    // Eigen::Vector3f max_bound;
    Dart2Voxel_Converter()
        : Node("d2v_conv")
    {
        array_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("Dart_Voxels", 10);

        // static tf2 ros2 transform to broadcast start and end of grid as transforms (used for visualization in rviz)
        tf_stat_bcr_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

        // tf2 buffer required for operation
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());

        // tf2 listener to retrieve transforms
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // initialize transform from robot base to mocap to find dart locations wrt robot base
        while (!tf_buffer_->canTransform("world", "panda_link0", tf2::TimePointZero, 0ms) && rclcpp::ok())
        {
        }
        geometry_msgs::msg::TransformStamped t;

        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "world", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }
        // RCLCPP_INFO(this->get_logger(), "Transform: w=%.3f, x=%.3f, y=%.3f, z=%.3f", t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z);
        rot = q2R(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
        T.block(0, 0, 3, 3) = rot;
        T.block(0, 3, 3, 1) << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;

        // Create subscriber that retrieves dart information from topic
        dart_sub = this->create_subscription<matrix_msgs::msg::Dartlist>(
            "Detected_Dartlist", 10, std::bind(&Dart2Voxel_Converter::dart_callback, this, std::placeholders::_1));

        // Create timer that updates local blaster position and orientation
        // blaster_timer_ = this->create_wall_timer(100ms, std::bind(&Dart2Voxel_Converter::blaster_callback, this));

        // minimum and maximum coords of the grid
        // min_bound << 0, 0, 0;
        // max_bound << SIZE_X, SIZE_Y, SIZE_Z;

        // run transform initializer
        // this->transform_init();

        // Initialize timer at 1kHz
        // timer_ = this->create_wall_timer(
        //     100ms, std::bind(&Dart2Voxel_Converter::timer_callback, this));
        RCLCPP_INFO(this->get_logger(), "DART INFO");
    }

private:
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
    void ray_points(vector_t acc, vector_t vel, vector_t pos, vector_t *ray_vals)
    {
        double dt=1/7;
        for (int i = 0; i < RAY_LEN; i++)
        {
            ray_vals[i] = vec_add(vec_mult(i, vel), pos);
        }
        return;
    }
    void dart_callback(const matrix_msgs::msg::Dartlist &list)
    {
        visualization_msgs::msg::Marker marker;
        visualization_msgs::msg::MarkerArray array;

        marker.header.frame_id = "panda_link0";
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.scale.x = 0.05; // Size of voxel in meters
        marker.scale.y = 0.05;
        marker.scale.z = 0.05;
        marker.color.r = 1.0f; // Red color for markers
        marker.color.a = 1.0;
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;

        for (int i = 0; i < list.length; i++)
        {
            if (!list.dart[i].name.empty())
            {

                // need to get dart wrt panda_link0
                // Transform dart position from mocap frame to panda_link0 frame
                // RCLCPP_INFO(this->get_logger(), "Dart position: x=%.3f, y=%.3f, z=%.3f", list.dart[i].pos.x, list.dart[i].pos.y, list.dart[i].pos.z);

                Eigen::Vector4d temp = T * Eigen::Vector4d(
                                               list.dart[i].pos.x,
                                               list.dart[i].pos.y,
                                               list.dart[i].pos.z,
                                               1.0);

                Eigen::Vector3d temp2 = rot * Eigen::Vector3d(
                                                  list.dart[i].vel.x,
                                                  list.dart[i].vel.y,
                                                  list.dart[i].vel.z);
                temp2.normalize();

                Eigen::Vector3d temp3 = rot * Eigen::Vector3d(
                                    list.dart[i].acc.x,
                                    list.dart[i].acc.y,
                                    list.dart[i].acc.z);
                temp3.normalize();

                // Compute ray values in panda_link0 frame
                ray_points(
                    {temp3(0), temp3(1), temp3(2)},                // Acceleration vector
                    {temp2(0), temp2(1), temp2(2)},                // Velocity vector
                    {temp(0) * 100, temp(1) * 100, temp(2) * 100}, // Transformed position
                    &ray_values[i * RAY_LEN]);

                for (int j = 0; j < RAY_LEN; j++)
                {
                    vector_t val = to_nearest_voxel(ray_values[i * RAY_LEN + j]);
                    // RCLCPP_INFO(this->get_logger(), "Voxel value: x=%.3f, y=%.3f, z=%.3f", val.x, val.y, val.z);

                    // Skip if the voxel is outside bounds
                    if (val.x < -SIZE_X / 2 || val.x > SIZE_X / 2 || val.y < -SIZE_Y / 2 || val.y > SIZE_Y / 2 || val.z < 0 || val.z > SIZE_Z)
                        continue;

                    // Set marker properties
                    marker.id = i * RAY_LEN + j;          // Unique marker ID
                    marker.pose.position.x = val.x / 100; // Convert to meters for markers
                    marker.pose.position.y = val.y / 100;
                    marker.pose.position.z = val.z / 100;

                    // Adjust marker color for each dart
                    marker.color.b = 1.0f - i * 0.2f;

                    // Add marker to array
                    array.markers.push_back(marker);
                }
            }
        }

        // Publish markers
        array_pub->publish(array);
    }
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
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
    rclcpp::Subscription<matrix_msgs::msg::Dartlist>::SharedPtr dart_sub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr array_pub;
    vector_t ray_orientation;
    vector_t ray_values[RAY_LEN * 5]; // Assuming 5 darts
    // maximum voxel dimensions
    // each voxel is 1 cm
    size_t num_x_voxels = SIZE_X;
    size_t num_y_voxels = SIZE_Y;
    size_t num_z_voxels = SIZE_Z;
    Eigen::Matrix4d T;
    Eigen::Matrix3d rot;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Dart2Voxel_Converter>());
    rclcpp::shutdown();
    return 0;
}
