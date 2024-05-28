#include <iostream>
#include <Eigen/Eigen>
#include "hpc_comm/amanatidesWooAlgorithm.h"
#include <vector>
#include "hpc_comm/Ray.h"
#include "hpc_comm/Grid3D.h"
#include "messages_cpp/msg/objectros.hpp"
#include "rclcpp/rclcpp.hpp"
// #include "vicontransformpub_cpp/blasterpub.hpp"

using namespace std;

class HPC_Communicator : public rclcpp::Node
{
public:
    HPC_Communicator()
        : Node("hpc_communicator")
    {
        // tf_buffer_ =
        //     std::make_unique<tf2_ros::Buffer>(this->get_clock());
        // tf_listener_ =
        //     std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_ = this->create_wall_timer(
            1000ms, std::bind(&HPC_Communicator::timer_callback, this));
        blaster_sub = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 10, std::bind(&HPC_Communicator::blaster_callback, this, std::placeholders::_1));
        blasterPos << 0, 0, 0;
        blasterDir << 0, 0, 1;

    }

private:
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
    void timer_callback()
    {   std::vector<uint16_t> objlist(6885);
        std::vector<bool> accessed(objlist.size(), false);

        size_t num_x_voxels = 34;
        size_t num_y_voxels = 34;
        size_t num_z_voxels = 30;
        Eigen::Vector3f min_bound(-85, -85, -35);
        Eigen::Vector3f max_bound(85, 85, 115);
        Grid3D grid(min_bound, max_bound, num_x_voxels, num_y_voxels, num_z_voxels);
        Ray ray(blasterPos, blasterDir);
        amanatidesWooAlgorithm(ray, grid, 0.0, 1.0, objlist, accessed);
        objlist.clear();
        objlist.shrink_to_fit();

        accessed.clear();
        accessed.shrink_to_fit();
        
    }
    void blaster_callback(const messages_cpp::msg::Objectros &msg)
    {
        // get robot EE and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z;
            Eigen::Vector3f v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<messages_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Vector3f blasterPos, blasterDir;
    
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HPC_Communicator>());
    rclcpp::shutdown();
    return 0;
}
// every iteration, record the 3d voxel as a 1d equivalent and store in the 65 length vector
