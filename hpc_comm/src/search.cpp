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
#include "messages_cpp/msg/searchresp.hpp"
#include "messages_cpp/msg/searchreq.hpp"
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

// Common includes
#include <time.h>
extern "C"
{
#include "grid.h"
#include "util/benchmark.h"
#include "util/coordinates.h"
#include "util/definitions.h"
#include "util/linalg.h"
#include "msgs.h"
}

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
#endif

#ifndef ELBOW_POSITIONS
#define ELBOW_POSITIONS 8UL
#endif

// Number of iterations to send and recv grid + responce
#define LOOP_ITERATIONS 100
using namespace std::chrono_literals;

class SearchNode : public rclcpp::Node
{
public:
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

        publisher_ = this->create_publisher<messages_cpp::msg::Searchresp>("Search_Response", 1);

        subscription_ = this->create_subscription<messages_cpp::msg::Searchreq>(
            "Search_Request", 1, std::bind(&SearchNode::search_request, this, std::placeholders::_1));

        // joints_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        //     "franka/joint_states", 10, std::bind(&SearchNode::joint_update, this, std::placeholders::_1));

        // //Timer to test search requests to HPC
        // timer_ = this->create_wall_timer(
        //     2000ms, std::bind(&SearchNode::search_request, this));

        tf2_timer_ = this->create_wall_timer(
            1ms, std::bind(&SearchNode::tf2_timer_callback, this));
        flip = false;
        counter = 0;
    }

private:
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }

    void ray_points(vector_t ray_ort, vector_t ray_og, vector_t *ray_vals, unsigned int size)
    {
        for (int i = 0; i < 500; i++)
        {
            // ray_vals[i] = vec_add(to_nearest_voxel((vec_mult(i, ray_ort), ray_og)), (vector_t){0.5, 0.5, 0.5});
            ray_vals[i] = vec_add(vec_mult(i, ray_ort), ray_og);

            // ray_vals[i] = round_nearest_half(ray_vals[i]);
        }

        return;
    }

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
        printf("Connected to server at %lld\n", time_connect);

        /************* END Network Init *****************/

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        /****************** BEGIN Send Init Message *********************/
        msg_init_t initMsg;
        initMsg.header.msgtype = eMSGINIT;
        initMsg.header.msg_size = MSG_SIZE(msg_init_t);
        initMsg.grid_size = pGrid->max;
        initMsg.grid_len = pGrid->len;

        send(soc, &initMsg, sizeof(initMsg), 0);
        // send(soc, init_buff, n_init_buff, 0);

        // return 0;

        /****************** END Send Init Message *********************/
    }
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

    // double shift_calc(long unsigned int i)
    // {
    //     return atan((vec_S_W[0] * vec_S_W.norm()) / (vec_S_W[1] * vec_S_W[2])) - ((1.5) / (ELBOW_POSITIONS - 2)) * (ELBOW_POSITIONS / 2 - i);
    // }
    void search_request(const messages_cpp::msg::Searchreq &msg) // const messages_cpp::msg::Searchreq &msg
    {

        /****************** BEGIN GET BLASTER INFO *********************/

        // Create grid struct for grid search
        // Grid3D grid((Eigen::Vector3f){0, 0, 0}, (Eigen::Vector3f){SIZE_X, SIZE_Y, SIZE_Z}, SIZE_X, SIZE_Y, SIZE_Z);

        // initialize blaster as an infinite ray
        // Ray ray(blasterPos, blasterDir);
        ray_points(ray_orientation, ray_origin, &ray_values[0], SIZE_X);

        /****************** END GET BLASTER INFO *********************/

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        // Get the time before the transmit loop starts
        long long time_init = UTCTimeMS();

        long long *iteration_times = (long long *)malloc(LOOP_ITERATIONS * sizeof(long long));
        long long max_time = 0, min_time = 9999999;
        int max_time_iter = 0, min_time_iter = 0;
        int iter = 0;

        long long time_request_init = UTCTimeMS();
        RCLCPP_INFO(this->get_logger(), "Search Reguest");
        memset(pGrid->array, 1, sizeof(pGrid->array));

        for (int i = 0; i < 500; i++)
        {
            if ((ray_values[i].x + ray_origin.x / 100 < SIZE_X) && (ray_values[i].x + ray_origin.x / 100 > 0) && (ray_values[i].y + ray_origin.y / 100 < SIZE_Y) && (ray_values[i].y + ray_origin.y / 100 > 0) && (ray_values[i].z + ray_origin.z / 100 < SIZE_Z) && (ray_values[i].z + ray_origin.z / 100 > 0))
            {
                pGrid->array[to1D(ray_values[i])] = 0;
            }
        }

        // cartesian_t start = {msg.start.position.x, msg.start.position.y, msg.start.position.z},
        //             target = {msg.target.position.x, msg.target.position.y, msg.target.position.z};

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;
        // if (flip == true)
        // {
        //     flip = false;
        //     // requestMsg.start = {70, 50, 60};
        //     requestMsg.start = (cartesian_t){shift(round(msg.start.position.x), SIZE_X), shift(round(msg.start.position.y), SIZE_Y), shift(round(msg.start.position.z), SIZE_Z)}; //{msg.start.position.x, msg.start.position.y, msg.start.position.z}
        //     requestMsg.target = {70, 20, 60};
        // }
        // else
        // {
        //     flip = true;
        //     // requestMsg.start = {70, 20, 60};
        //     requestMsg.start = (cartesian_t){shift(round(msg.start.position.x), SIZE_X), shift(round(msg.start.position.y), SIZE_Y), shift(round(msg.start.position.z), SIZE_Z)}; //{msg.start.position.x, msg.start.position.y, msg.start.position.z}
        //     requestMsg.target = {70, 50, 60};
        // }

        requestMsg.start = (cartesian_t){shift(round(msg.start.position.x), SIZE_X), shift(round(msg.start.position.y), SIZE_Y), shift(round(msg.start.position.z), SIZE_Z)}; //{msg.start.position.x, msg.start.position.y, msg.start.position.z}
        requestMsg.target = (cartesian_t){shift(round(msg.start.position.x), SIZE_X), shift(round(msg.start.position.y), SIZE_Y), (shift(round(msg.start.position.z), SIZE_Z) <= 10) ? SIZE_Z / 2 : (shift(round(msg.start.position.z), SIZE_Z))};

        // counter++;
        // if (counter >= 7)
        // {
        //     // counter = 0;
        // }
        requestMsg.elbow_shift = 3;

        requestMsg.orientation = {msg.start.orientation.x, msg.start.orientation.y, msg.start.orientation.z, msg.start.orientation.w}; // 0.92, -0.38, 1.32E-12, 3.12E-12
        requestMsg.packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        requestMsg.header.msg_size = MSG_SIZE(msg_request_t) + requestMsg.packed_size * sizeof(uint32_t);
        printf("Packed Size: %d\n", requestMsg.packed_size);

        long long request_time = UTCTimeMS();

        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, requestMsg.packed_size * sizeof(uint32_t), 0);
        sent = true;

        // END Send Request

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);

        // WAIT for server responce

        // Server only responds with OK
        // @WARN UNIMPL

        msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));
        recv(soc, pResp, sizeof(msg_response_t), MSG_WAITALL);
        pResp->path = (vec7d_t *)malloc(pResp->path_size);
        recv(soc, pResp->path, pResp->path_size, MSG_WAITALL);

        // long long responce_time = UTCTimeMS();

        messages_cpp::msg::Searchresp response = messages_cpp::msg::Searchresp();
        messages_cpp::msg::Vector7 vec = messages_cpp::msg::Vector7();
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest loop");

        for (int i = 0; i < pResp->path_size / sizeof(vec7d_t); i++)
        {
            for (int j = 0; j < 7; j++)
            {
                vec.q[j] = pResp->path[i][j];
            }
            // RCLCPP_INFO(this->get_logger(), "assigned path to vector");
            response.path.push_back(vec);
        }
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest end loop");
        publisher_->publish(response);
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest published");

        // close(soc);
        grid_free(&pGrid);
        FREE(iteration_times);
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest done");
    }
    const Eigen::Vector3i to3D(unsigned int idx)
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
    int to1D(vector_t t)
    {
        return (t.z * SIZE_X * SIZE_Y) + (t.y * SIZE_X) + t.x;
    }
    int shift(int num, int SIZE)
    {
        if (num < 0)
            return 0;
        else if (num > SIZE)
            return SIZE;
        else
            return num;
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
            t = tf_buffer_->lookupTransform("grid_start", "blaster", tf2::TimePoint(), 0ms);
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

        blasterDir = qv(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w, (Eigen::Vector3f){0, 1, 0}); // Orientation
        blasterDir = blasterDir.normalized();
        ray_orientation = (vector_t){(blasterDir(0)), (blasterDir(1)), (blasterDir(2))};

        // try
        // {
        //     t = tf_buffer_->lookupTransform("panda_link0", "panda_link5", tf2::TimePoint(), 0ms);
        // }
        // catch (const tf2::TransformException &ex)
        // {
        //     RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
        //                 ex.what());
        //     return;
        // }

        // try
        // {
        //     t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
        // }
        // catch (const tf2::TransformException &ex)
        // {
        //     // RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
        //     // ex.what());
        //     return;
        // }
        // q = {t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w};
    }

    rclcpp::Publisher<messages_cpp::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<messages_cpp::msg::Searchreq>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_subscription_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    Eigen::Vector3f blasterPos, blasterDir, vec_S_W;
    int soc;
    float wrist_pos;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr tf2_timer_;
    bool flip;
    bool sent = false;
    int counter;
    quaternion_t q;
    vector_t ray_orientation;
    vector_t ray_origin;
    vector_t ray_values[500]; // 5 metres
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}