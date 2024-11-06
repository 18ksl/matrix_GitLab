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

// define benchmark and free
#define BENCHMARK(timestamp) timestamp = (1000.00 * (double)(clock() - timestamp) / CLOCKS_PER_SEC)

#define FREE(arr)    \
    if (arr != NULL) \
    {                \
        free(arr);   \
        arr = NULL;  \
    }

void search(const std::shared_ptr<ros2_vicon_cpp::srv::Search::Request> ros_request,
            std::shared_ptr<ros2_vicon_cpp::srv::Search::Response> ros_response, int soc)
{
    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Incoming search request\nstart: %0.2f %0.2f %0.2f"
                                              "\ntarget: %0.2f %0.2f %0.2f",
                ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z,
                ros_request->target.position.x, ros_request->target.position.y, ros_request->target.position.z);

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

    // cartesian_t start = {ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z},
    //             target = {ros_request->target.position.x, ros_request->target.position.y, ros_request->target.position.z};

    // Send a request
    msg_request_t requestMsg;
    requestMsg.header.msgtype = eMSGREQUEST;

    requestMsg.start = (cartesian_t){shift(round(ros_request->start.position.x), SIZE_X), shift(round(ros_request->start.position.y), SIZE_Y), shift(round(ros_request->start.position.z), SIZE_Z)}; //{ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z}
    requestMsg.start = (cartesian_t){shift(round(ros_request->start.position.x), SIZE_X), shift(round(ros_request->start.position.y), SIZE_Y), shift(round(ros_request->start.position.z), SIZE_Z)}; //{ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z}

    // requestMsg.start = (cartesian_t){shift(round(ros_request->start.position.x), SIZE_X), shift(round(ros_request->start.position.y), SIZE_Y), shift(round(ros_request->start.position.z), SIZE_Z)}; //{ros_request->start.position.x, ros_request->start.position.y, ros_request->start.position.z}
    // requestMsg.target = (cartesian_t){shift(round(ros_request->start.position.x), SIZE_X), shift(round(ros_request->start.position.y), SIZE_Y), (shift(round(ros_request->start.position.z), SIZE_Z) <= 10) ? SIZE_Z / 2 : (shift(round(ros_request->start.position.z), SIZE_Z))};

    requestMsg.elbow_shift = 3;

    requestMsg.orientation = {ros_request->start.orientation.x, ros_request->start.orientation.y, ros_request->start.orientation.z, ros_request->start.orientation.w}; // 0.92, -0.38, 1.32E-12, 3.12E-12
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

    matrix_msgs::msg::Searchresp response = matrix_msgs::msg::Searchresp();
    matrix_msgs::msg::Vector7 vec = matrix_msgs::msg::Vector7();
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

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Sending back successful response.");
    ros_response->path = ros_request->a + ros_request->b;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    /************* BEGIN Network Init *****************/
    int status, valread, soc;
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

    std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("search_request_server");

    auto service_callback = [&soc](const std::shared_ptr<ros2_vicon_cpp::srv::Search::Request> request,
                                   std::shared_ptr<ros2_vicon_cpp::srv::Search::Response> response)
    {
        search(request, response, soc);
    };
    auto service = node->create_service<ros2_vicon_cpp::srv::Search>("search", service_callback);

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Ready to send to HPC.");

    rclcpp::spin(node);
    rclcpp::shutdown();
}