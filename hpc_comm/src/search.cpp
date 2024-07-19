/**
 * @file main.c
 * @author Jacob Chisholm (https://Jchisholm204.github.io) and Kieran Lachmansingh
 * @brief
 * @version 0.1
 * @date 2024-06-04
 *
 * @copyright Copyright (c) 2024
 *
 */

// Custom includes
#include "hpc_comm/comms.hpp"
#include "hpc_comm/main.hpp"
#include "hpc_comm/Ray.h"
#include "hpc_comm/Grid3D.h"
#include "messages_cpp/msg/searchresp.hpp"
#include "messages_cpp/msg/searchreq.hpp"
#include "constants.hpp"
#include "hpc_comm/amanatidesWooAlgorithm.h"

// System includes
#include <stdlib.h>
#include <stdio.h>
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
#include "msgs.h"
}

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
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

        publisher_ = this->create_publisher<messages_cpp::msg::Searchresp>("Search_Response", 10);

        subscription_ = this->create_subscription<messages_cpp::msg::Searchreq>(
            "Search_Request", 10, std::bind(&SearchNode::search_request, this, std::placeholders::_1));

        joints_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "franka/joint_states", 10, std::bind(&SearchNode::joint_update, this, std::placeholders::_1));
    }

private:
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
    void search_request(const messages_cpp::msg::Searchreq &msg)
    {
        /****************** BEGIN GET BLASTER INFO *********************/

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
        Grid3D grid((Eigen::Vector3f){0, 0, 0}, (Eigen::Vector3f){SIZE_X, SIZE_Y, SIZE_Z}, SIZE_X, SIZE_Y, SIZE_Z);

        // initialize blaster as an infinite ray
        Ray ray(blasterPos, blasterDir);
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

        amanatidesWooAlgorithm(ray, grid, 0.0, 1.0, pGrid->array);

        // cartesian_t start = {msg.start.position.x, msg.start.position.y, msg.start.position.z},
        //             target = {msg.target.position.x, msg.target.position.y, msg.target.position.z};

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;
        requestMsg.start = {msg.start.position.x, msg.start.position.y, msg.start.position.z};
        requestMsg.start_wrist_rads=wrist_pos;
        requestMsg.target = {msg.target.position.x, msg.target.position.y, msg.target.position.z};
        requestMsg.orientation = {msg.start.orientation.x, msg.start.orientation.y, msg.start.orientation.z, msg.start.orientation.w};
        requestMsg.packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        requestMsg.header.msg_size = MSG_SIZE(msg_request_t) + requestMsg.packed_size * sizeof(uint32_t);
        printf("Packed Size: %d\n", requestMsg.packed_size);

        long long request_time = UTCTimeMS();

        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, requestMsg.packed_size * sizeof(uint32_t), 0);
        // END Send Request

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);

        // WAIT for server responce

        // Server only responds with OK
        // @WARN UNIMPL

        uint8_t rx_buf[4] = {0, 0, 0, 0};
        while (rx_buf[0] != 'O' && rx_buf[1] != 'K')
            recv(soc, rx_buf, 3, MSG_WAITALL);
        printf("%s\n", rx_buf);

        long long responce_time = UTCTimeMS();
        printf("Took %lld ms to receive responce to request %d\n", responce_time - request_time, iter);

        long long tResponce = responce_time - request_time;

        iteration_times[iter] = tResponce;

        if (tResponce > max_time)
        {
            max_time = tResponce;
            max_time_iter = iter;
        }
        if (tResponce < min_time && tResponce > 5)
        {
            min_time = tResponce;
            min_time_iter = iter;
        }
        iter++;

        // long long time_final = UTCTimeMS();

        // printf("Program Runtime: %lld ms\n", time_final - time_init);
        // printf("Average runtime per cycle = %lf\n", (double)(time_final - time_init) / (double)LOOP_ITERATIONS);

        // printf("Max time %lld, min time: %lld\n", max_time, min_time);

        // long long quarter_time = 0;
        // for (int i = 0; i < LOOP_ITERATIONS / 4; i++)
        // {
        //     quarter_time += iteration_times[i];
        // }
        // quarter_time /= (LOOP_ITERATIONS / 4);
        // printf("First Quarter Average: %lld ms\n", quarter_time);

        // quarter_time = 0;
        // for (int i = LOOP_ITERATIONS / 4; i < LOOP_ITERATIONS / 2; i++)
        // {
        //     quarter_time += iteration_times[i];
        // }
        // quarter_time /= (LOOP_ITERATIONS / 4);

        // printf("Second Quarter Average: %lld ms\n", quarter_time);

        // quarter_time = 0;
        // for (int i = LOOP_ITERATIONS / 2; i < LOOP_ITERATIONS * 3 / 4; i++)
        // {
        //     quarter_time += iteration_times[i];
        // }
        // quarter_time /= (LOOP_ITERATIONS / 4);

        // printf("Third Quarter Average: %lld ms\n", quarter_time);

        // quarter_time = 0;
        // for (int i = LOOP_ITERATIONS * 3 / 4; i < LOOP_ITERATIONS; i++)
        // {
        //     quarter_time += iteration_times[i];
        // }
        // quarter_time /= (LOOP_ITERATIONS / 4);

        // printf("Fourth Quarter Average: %lld ms\n", quarter_time);

        close(soc);
        grid_free(&pGrid);
        FREE(iteration_times);
    }
    void joint_update(const sensor_msgs::msg::JointState &msg) {
        wrist_pos=msg.position[6];
    }

    rclcpp::Publisher<messages_cpp::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<messages_cpp::msg::Searchreq>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_subscription_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    Eigen::Vector3f blasterPos, blasterDir;
    int soc;
    float wrist_pos;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}