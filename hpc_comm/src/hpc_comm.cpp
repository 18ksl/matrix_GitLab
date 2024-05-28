#include <iostream>
#include <Eigen/Eigen>
#include "hpc_comm/amanatidesWooAlgorithm.h"
#include <vector>
#include "hpc_comm/Ray.h"
#include "hpc_comm/Grid3D.h"
#include "messages_cpp/msg/objectros.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std;

class HPC_Communicator : public rclcpp::Node
{
public:
    HPC_Communicator()
        : Node("hpc_communicator")
    {
        // Initialize timer at 1kHz
        timer_ = this->create_wall_timer(
            1000ms, std::bind(&HPC_Communicator::timer_callback, this));
        // Create subscriber that retrieves blaster position and orientation from topic
        blaster_sub = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 10, std::bind(&HPC_Communicator::blaster_callback, this, std::placeholders::_1));

        // // Debug static vectors for blaster
        // blasterPos << 0, 0, 0;
        // blasterDir << 0, 0, 1;
    }

private:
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
    // timer callback function
    void timer_callback()
    {
        // initialize grid based on maximum size of grid occupancy
        std::vector<uint32_t> objlist(100); // stores object locations as 1D array
        // since this is 100^3 the longest ray that can travel through must be 100 voxels long.
        // according to the formula to "flatten" (see to1D functions), the largest value will 
        // be 1 010 010, therefore we need the number of bits = log_2(1010100) ~= 21 therefore use
        // uint32
        
        // records information on which index of objlist has been accessed to remove all empty locations at the end
        std::vector<bool> accessed(objlist.size(), false);

        // maximum voxel dimensions
        // each voxel is 5 cm
        size_t num_x_voxels = 100;
        size_t num_y_voxels = 100;
        size_t num_z_voxels = 100;

        // minimum and maximum coords of the grid
        Eigen::Vector3f min_bound(-250, -250, -250);
        Eigen::Vector3f max_bound( 250,  250,  250);
        
        // create grid according to library
        Grid3D grid(min_bound, max_bound, num_x_voxels, num_y_voxels, num_z_voxels);
        // initialize blaster as an infinite ray
        Ray ray(blasterPos, blasterDir);
        //identify voxels
        amanatidesWooAlgorithm(ray, grid, 0.0, 1.0, objlist, accessed);
        // clear object list and accessed list
        objlist.clear();
        objlist.shrink_to_fit();

        accessed.clear();
        accessed.shrink_to_fit();
    }
    // stores blaster information
    void blaster_callback(const messages_cpp::msg::Objectros &msg)
    {
        // get robot EE and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z; //Position
            Eigen::Vector3f v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);//Orientation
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
