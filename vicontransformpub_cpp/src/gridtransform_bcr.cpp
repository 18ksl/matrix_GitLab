#include <functional>
#include <memory>
#include <sstream>
#include <string>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include <fstream>
#include "hpc_comm/constants.hpp"

class GridPublisher : public rclcpp::Node
{
public:
    GridPublisher()
        : Node("grid_publisher")
    {

        // Initialize the transform broadcaster
        // static tf2 ros2 transform to broadcast start and end of grid as transforms (used for visualization in rviz)
        tf_stat_bcr_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
        transform_init();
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

        t.transform.translation.x = -(double)SIZE_X / 200.0; // divided by 100 to convert from cm to metres and by 2 because its SIZE total in both directions
        t.transform.translation.y = -(double)SIZE_Y / 200.0;
        t.transform.translation.z = 0.0;

        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = 0; //-0.7071068
        t.transform.rotation.w = 1; // 0.7071068

        // broadcast transform to ros2
        tf_stat_bcr_->sendTransform(t);

        //////// broadcast end of grid

        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "panda_link0";
        t.child_frame_id = "grid_end";

        // RCLCPP_INFO(this->get_logger(), "max_bound %f", max_bound(0));

        t.transform.translation.x = (double)SIZE_X / 200.0; // divided by 100 to convert from cm to metres
        t.transform.translation.y = (double)SIZE_Y / 200.0;
        t.transform.translation.z = (double)SIZE_Z / 100.0; // not the z axis tho, thats still 80 from the base of the robot to the top

        t.transform.rotation.x = 0;
        t.transform.rotation.y = 0;
        t.transform.rotation.z = 0; //-0.7071068
        t.transform.rotation.w = 1; // 0.7071068

        // broadcast transform to ros2
        tf_stat_bcr_->sendTransform(t);
        RCLCPP_INFO(this->get_logger(), "transform set");
    }
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GridPublisher>());
    rclcpp::shutdown();
    return 0;
}