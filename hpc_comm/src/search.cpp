/**
 * @file search.cpp
 * @author Jacob Chisholm (https://Jchisholm204.github.io) and Kieran Lachmansingh
 * @brief
 * @version 0.1
 * @date 2024-06-04
 *
 * @copyright Copyright (c) 2024
 *
 */

// Custom includes
// #include "hpc_comm/comms.hpp"
#include "hpc_comm/main.hpp"
#include "matrix_msgs/msg/searchresp.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "constants.hpp"

// System includes
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <sys/time.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>
#include <arpa/inet.h>
#include "rclcpp/rclcpp.hpp"
#include <string>
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/exceptions.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/static_transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <vector>
#include <iostream>
#include <Eigen/Eigen>
#include "sensor_msgs/msg/joint_state.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

// Common includes
#include <time.h>
extern "C"
{
#include "libcomm/structs/grid.h"
#include "libcomm/util/benchmark.h"
#include "libcomm/defs/coordinates.h"
#include "libcomm/defs/definitions.h"
#include "libcomm/util/linalg.h"
#include "libcomm/comms/msgs.h"
#include "kinematics.h"
}

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
#endif

#ifndef ELBOW_POSITIONS
#define ELBOW_POSITIONS 8U
#endif

using namespace std::chrono_literals;
using namespace Eigen;
class SearchNode : public rclcpp::Node
{
public:
    struct Line
    {
        Vector3d point;     // A point on the line
        Vector3d direction; // Direction vector of the line
    };
    SearchNode()
        : Node("search_node")
    {
        // Run initialization of network and save socket
        init();

        // static tf2 ros2 transform to broadcast start and end of grid as transforms (used for visualization in rviz)
        tf_stat_bcr_ =
            std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);

        // tf2 buffer required for operation
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());

        // tf2 listener to retrieve transforms
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // timer to collect blaster position and orientation data
        tf2_timer_ = this->create_wall_timer(
            1ms, std::bind(&SearchNode::tf2_timer_callback, this));
        // publisher that sends solution path to controller
        publisher_ = this->create_publisher<matrix_msgs::msg::Searchresp>("Search_Response", 1);
        // subscriber to get updated joint positions of robot
        joint_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 1, std::bind(&SearchNode::joint_request, this, std::placeholders::_1));
        // subscriber that listens for when a search request is needed (from collision detection node)
        subscription_ = this->create_subscription<matrix_msgs::msg::Searchreq>(
            "Search_Request", 1, std::bind(&SearchNode::update_request, this, std::placeholders::_1));

        geometry_msgs::msg::TransformStamped t;

        std::this_thread::sleep_for(2s);

        // initialize transform from robot base to mocap to find dart locations wrt robot base
        while (!tf_buffer_->canTransform("world", "panda_link0", tf2::TimePointZero, 0ms) && rclcpp::ok())
        {
        }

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

        rot = q2R(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
        T.block(0, 0, 3, 3) = rot;
        T.block(0, 3, 3, 1) << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;

        while (!tf_buffer_->canTransform("panda_link0", "panda_link7", tf2::TimePointZero, 0ms) && rclcpp::ok())
        {
        }

        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link7", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
        }
        saved_request.start.position.x = t.transform.translation.x * 100; // to convert to cm
        saved_request.start.position.y = t.transform.translation.y * 100; // to convert to cm
        saved_request.start.position.z = t.transform.translation.z * 100; // to convert to cm
        saved_request.start.orientation.x = t.transform.rotation.x;
        saved_request.start.orientation.y = t.transform.rotation.y;
        saved_request.start.orientation.z = t.transform.rotation.z;
        saved_request.start.orientation.w = t.transform.rotation.w;

        // save starting position and orientation of end effector
        start_pos = (vector_t){(saved_request.start.position.x), (saved_request.start.position.y), (saved_request.start.position.z)};
        start_ori = (quaternion_t){(saved_request.start.orientation.x), (saved_request.start.orientation.y), (saved_request.start.orientation.z), (saved_request.start.orientation.w)};
    }

private:
    // function that rounds a vector
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }
    // function that uses the acceleration, velocity and position of a vector to determine where it is projected to travel
    // values are recorded in ray_vals
    void ray_points(vector_t acc, vector_t vel, vector_t pos, vector_t *ray_vals)
    {
        double dt = 1 / 7;
        for (int i = 0; i < RAY_LEN; i++)
        {
            ray_vals[i] = vec_add(vec_mult(i, vel), pos);
        }
        return;
    }
    // function that uses the direction and position of a vector to determine where it is projected to travel
    // values are recorded in ray_vals
    void ray_points(vector_t ray_ort, vector_t ray_og, vector_t *ray_vals)
    {
        for (int i = 0; i < RAY_LEN; i++)
        {
            // ray_vals[i] = vec_add(to_nearest_voxel((vec_mult(i, ray_ort), ray_og)), (vector_t){0.5, 0.5, 0.5});
            ray_vals[i] = vec_add(vec_mult(i, ray_ort), ray_og);

            // ray_vals[i] = round_nearest_half(ray_vals[i]);
        }

        return;
    }
    // initialization for connecting to supercomputer
    void init()
    {
        /************* BEGIN Network Init *****************/
        int status, valread;
        struct sockaddr_in serv_addr;
        if ((soc = socket(AF_INET, SOCK_STREAM, 0)) < 0)
        {
            perror("socket");
            exit(EXIT_FAILURE);
        }

        serv_addr.sin_family = AF_INET;
        serv_addr.sin_port = htons(PORT);

        if (inet_pton(AF_INET, "127.0.0.1", &serv_addr.sin_addr) <= 0)
        {
            perror("invalid address");
            exit(EXIT_FAILURE);
        }

        if ((status = connect(soc, (struct sockaddr *)&serv_addr, sizeof(serv_addr))) < 0)
        {
            perror("connection failed");
            exit(EXIT_FAILURE);
        }

        long long time_connect = UTCTimeMS();
        // printf("Connected to server at %lld\n", time_connect);

        /************* END Network Init *****************/

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        /****************** BEGIN Send Init Message *********************/
        // Send an initial msg containing the size of the grid and how many elbow variations are expected
        msg_init_t initMsg;
        initMsg.header.msgtype = eMSGINIT;
        initMsg.grid_size = pGrid->max;
        memcpy(&initMsg.grid_size, &pGrid->max, sizeof(cartesian_t));
        initMsg.grid_len = pGrid->len;
        initMsg.n_elbow_variations = ELBOW_POSITIONS;

        send(soc, &initMsg, sizeof(msg_init_t), 0);

        sent_req_flag = false;

        // return 0;

        /****************** END Send Init Message *********************/
    }
    // function that records the current robot joint positions
    void joint_request(const sensor_msgs::msg::JointState &msg)
    {
        joints = msg;
    }
    // function that generates and sends a request to the supercomputer
    void update_request(const matrix_msgs::msg::Searchreq &msg)
    {
        // RCLCPP_INFO(this->get_logger(), "update request");

        // this function updates saved search request and then performs a search request
        saved_request = msg;

        search_request();
    }
    // math function that rotates a vector according to a quaternion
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

    void tf2_timer_callback()
    {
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
        Eigen::Vector3d blasterPos, blasterDir;

        blasterDir = qv(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w, (Eigen::Vector3d){0, 1, 0}); // Orientation
        blasterDir = blasterDir.normalized();
        ray_orientation = (vector_t){(blasterDir(0)), (blasterDir(1)), (blasterDir(2))};
    }
    // function that shifts the end effector target location when it is in collision
    vector_t shiftEE(vector_t &EE, vector_t &dir, bool backwards)
    {
        Eigen::Vector3d EE_temp(EE.x, EE.y, EE.z);
        EE_temp.normalize();
        Eigen::Vector3d dir_temp(dir.x, dir.y, dir.z);
        dir_temp.normalize();

        Vector3d minShift = EE_temp.cross(dir_temp);

        minShift.normalize();
        const int shift = 10;

        if (backwards)
        {
            return vec_sub(EE, (vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});
        }
        else
        {
            return vec_add(EE, (vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});
        }
    }

    void search_request()
    {

        auto start_time = std::chrono::high_resolution_clock::now();

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        /****************** BEGIN GET BLASTER INFO *********************/
        vector_t ray_values[RAY_LEN]; // 7 metres
        // record the line that the object travels through
        ray_points(ray_orientation, ray_origin, &ray_values[0]);
        // add all points of this line to the grid to be sent to supercomputer
        for (int i = 0; i < RAY_LEN; i++)
        {
            vector_t val = to_nearest_voxel(ray_values[i]);
            if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2) - 1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2) - 1 || val.z < 0 || val.z > SIZE_Z - 1)
                continue;
            {
                pGrid->array[grid_robot_position_to_index(val, pGrid->max)] = 0;
            }
        }
        // // add constant points for testing
        // for (int x = 28; x <= 32; x++) {
        //     for(int y=-5;y<=5;y++){
        //         for (int z = 45; z <= 55; z++) {
        //             pGrid->array[grid_vidx((vector_t){(double)x, (double)y, (double)z},pGrid->max)] = 0;
        //         }
        //     }

        // }
        /****************** END GET BLASTER INFO *********************/

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;

        requestMsg.start = (vector_t){round(saved_request.start.position.x), round(saved_request.start.position.y), round(saved_request.start.position.z)};

        // ...use the old request used to keep end effector in place
        requestMsg.target = requestMsg.start;

        memcpy(requestMsg.q, joints.position.data(), 7 * sizeof(double));

        // Clamp q[0] to -3pi/4 - 3pi/4 for elbow positions
        requestMsg.q[0] = std::max(-3 * M_PI_4, std::min(requestMsg.q[0], 3 * M_PI_4));

        if (saved_request.effector)
        {
            RCLCPP_INFO(this->get_logger(), "shifting EE!");
            requestMsg.target = shiftEE(requestMsg.target, ray_orientation, (requestMsg.target.x > 0) || (requestMsg.target.y < 0));
            requestMsg.target = {shift(requestMsg.target.x, SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.5 : requestMsg.target.z};
        }
        else
        {
            requestMsg.target = {shift((requestMsg.target.x), SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.75 : requestMsg.target.z};
            requestMsg.target.z >= SIZE_Z - 1 ? requestMsg.target.z = SIZE_Z - 2 : requestMsg.target.z;
        }

        // round target to nearest whole number
        requestMsg.target.x = round(requestMsg.target.x);
        requestMsg.target.y = round(requestMsg.target.y);
        requestMsg.target.z = round(requestMsg.target.z);

        RCLCPP_INFO(this->get_logger(), "target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

        // set current shift according to position of joint 1
        requestMsg.elbow_shift = round((2 * (requestMsg.q[0] + 3 * M_PI_4) / (3 * M_PI)) * ELBOW_POSITIONS);
        requestMsg.orientation = start_ori;

        // compress the grid
        size_t packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        size_t msg_size = MSG_SIZE(msg_request_t) + packed_size * sizeof(uint32_t);

        auto send_end_time = std::chrono::high_resolution_clock::now();
        auto send_duration = std::chrono::duration_cast<std::chrono::microseconds>(send_end_time - start_time);

        msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));

        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, packed_size * sizeof(uint32_t), 0);
        sent_req_flag = true;

        // END Send Request
        FREE(requestMsg.packed_grid);

        // WAIT for server responce

        // Server only responds with OK
        // @WARN UNIMPL

        // Receive main message
        recv(soc, pResp, sizeof(msg_response_t), MSG_WAITALL);

        // Allocate and receive the path
        pResp->path = (rpose_t *)malloc(pResp->n_path * sizeof(rpose_t));
        ssize_t receive = recv(soc, pResp->path, pResp->n_path * sizeof(rpose_t), MSG_WAITALL);
        matrix_msgs::msg::Vector7 vec = matrix_msgs::msg::Vector7();
        matrix_msgs::msg::Searchresp response = matrix_msgs::msg::Searchresp();

        if ((receive != -1) && (receive != 0))
        {
            for (int i = 0; i < pResp->n_path; i++)
            {
                for (int j = 0; j < 7; j++)
                {
                    vec.q[j] = pResp->path[i].joints[j];
                }
                RCLCPP_INFO(this->get_logger(), "response : %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", vec.q[0], vec.q[1], vec.q[2], vec.q[3], vec.q[4], vec.q[5], vec.q[6]);
                response.path.push_back(vec);
            }
        }
        sent_req_flag = false;

        // SEND PATH TO CONTROLLER
        publisher_->publish(response);
        FREE(pResp->path);
        FREE(pResp);

        auto end_time = std::chrono::high_resolution_clock::now();
        // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - send_end_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken to get response: %lld microseconds", duration.count());

        // duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken: %lld microseconds", duration.count());
    }
    // function to convert quaternion to rotation matrix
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
    double shift(double num, int SIZE)
    {
        if (num < -1 * (double){SIZE} / 2)
            return -1 * (double){SIZE} / 2;
        else if (num > (double){SIZE} / 2)
            return (double){SIZE} / 2;
        else
            return num;
    }

    rclcpp::Publisher<matrix_msgs::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<matrix_msgs::msg::Searchreq>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    std::chrono::time_point<std::chrono::high_resolution_clock> global_start_time;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    int soc;
    rclcpp::TimerBase::SharedPtr tf2_timer_;

    quaternion_t q;
    vector_t ray_values[RAY_LEN];
    vector_t target_loc;
    vector_t start_pos;
    quaternion_t start_ori;
    Eigen::Matrix4d T;
    Eigen::Matrix3d rot;
    bool sent_req_flag = false;
    matrix_msgs::msg::Searchreq saved_request;
    sensor_msgs::msg::JointState joints;
    vector_t ray_orientation;
    vector_t ray_origin;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}