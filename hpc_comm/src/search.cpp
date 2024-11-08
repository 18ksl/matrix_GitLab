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
#define ELBOW_POSITIONS 8U
#endif

// Number of iterations to send and recv grid + responce
#define LOOP_ITERATIONS 100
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

        publisher_ = this->create_publisher<matrix_msgs::msg::Searchresp>("Search_Response", 1);

        subscription_ = this->create_subscription<matrix_msgs::msg::Searchreq>(
            "Search_Request", 1, std::bind(&SearchNode::search_request, this, std::placeholders::_1));

        geometry_msgs::msg::TransformStamped t;

        // initialize transform from robot base to mocap to find dart locations wrt robot base
        while (!tf_buffer_->canTransform("world", "panda_link0", tf2::TimePointZero, 0ms) && rclcpp::ok())
        {
        }

        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link0", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        T.block(0, 0, 3, 3) = q2R(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
        T.block(0, 3, 3, 1) << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;

        // joints_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
        //     "franka/joint_states", 10, std::bind(&SearchNode::joint_update, this, std::placeholders::_1));

        // //Timer to test search requests to HPC
        // timer_ = this->create_wall_timer(
        //     2000ms, std::bind(&SearchNode::search_request, this));
        RCLCPP_INFO(this->get_logger(), "INIT");
    }

private:
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }

    void ray_points(vector_t ray_ort, vector_t ray_og, vector_t *ray_vals, unsigned int size)
    {
        for (int i = 0; i < RAY_LEN; i++)
        {
            // ray_vals[i] = vec_add(to_nearest_voxel((vec_mult(i, ray_ort), ray_og)), (vector_t){0.5, 0.5, 0.5});
            ray_vals[i * RAY_LEN] = vec_add(vec_mult(i, ray_ort), ray_og);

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
        // initMsg.header.msg_size = MSG_SIZE(msg_init_t);
        initMsg.grid_size = pGrid->max;
        initMsg.grid_len = pGrid->len;
        initMsg.n_elbow_variations = ELBOW_POSITIONS;

        send(soc, &initMsg, sizeof(initMsg), 0);
        // send(soc, init_buff, n_init_buff, 0);

        // return 0;

        /****************** END Send Init Message *********************/
    }

    // Function to calculate the shortest displacement vector between two lines
    Vector3d shortestDisplacementBetweenLines(const Line &line1, const Line &line2)
    {
        Vector3d p1 = line1.point;
        Vector3d p2 = line2.point;
        Vector3d d1 = line1.direction.normalized();
        Vector3d d2 = line2.direction.normalized();

        Vector3d p1p2 = p2 - p1;
        Vector3d d1_cross_d2 = d1.cross(d2);
        double crossMag = d1_cross_d2.norm();

        // If the lines are parallel, calculate perpendicular distance vector
        if (crossMag == 0)
        {
            return p1p2 - p1p2.dot(d1) * d1;
        }

        // Calculate the displacement vector between skew lines
        double t = (p1p2.dot(d1_cross_d2) / crossMag);
        return (p1p2.cross(d2).cross(d1)).normalized() * t;
    }

    // Function to calculate the minimum shift required to avoid obstacles
    vector_t calculateMinShift(const Line &endEffector, const matrix_msgs::msg::Dartlist &dartlist)
    {
        Vector3d minShift = Vector3d::Zero();
        double minDistance = std::numeric_limits<double>::infinity();

        for (int i = 0; i < dartlist.length; i++)
        {
            Line obstacle;
            obstacle.point << dartlist.dart[i].pos.x, dartlist.dart[i].pos.y, dartlist.dart[i].pos.z;
            obstacle.direction << dartlist.dart[i].vel.x, dartlist.dart[i].vel.y, dartlist.dart[i].vel.z;
            Vector3d shift = shortestDisplacementBetweenLines(endEffector, obstacle);
            double distance = shift.norm();

            // Update minimum shift if this obstacle is closer
            if (distance < minDistance)
            {
                minDistance = distance;
                minShift = shift;
            }
        }

        return (vector_t){minShift(0), minShift(1), minShift(2)};
    }

    void search_request(const matrix_msgs::msg::Searchreq &msg) // const matrix_msgs::msg::Searchreq &msg
    {

        /****************** BEGIN GET DART INFO *********************/
        for (int i = 0; i < msg.dartlist.length; i++)
        {
            Eigen::Vector4d temp = T * Eigen::Vector4d(msg.dartlist.dart[i].pos.x, msg.dartlist.dart[i].pos.y, msg.dartlist.dart[i].pos.z, 1);
            ray_points({msg.dartlist.dart[i].vel.x, msg.dartlist.dart[i].vel.y, msg.dartlist.dart[i].vel.z},
                       {temp(0), temp(1), temp(2)},
                       &ray_values[i * RAY_LEN], SIZE_X);
        }
        RCLCPP_INFO(this->get_logger(), "DART INFO");

        /****************** END GET DART INFO *********************/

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
        memset(pGrid->array, 1, sizeof(pGrid->array));

        RCLCPP_INFO(this->get_logger(), "GRID SET");

        // Check darts and record only those within bounds
        for (int j = 0; j < msg.dartlist.length; j++)
        {
            // Get dart's initial position
            Eigen::Vector4d temp = T * Eigen::Vector4d(msg.dartlist.dart[j].pos.x, msg.dartlist.dart[j].pos.y, msg.dartlist.dart[j].pos.z, 1);

            double pos_x = temp(0) / 100.0;
            double pos_y = temp(1) / 100.0;
            double pos_z = temp(2) / 100.0;

            for (int i = 0; i < RAY_LEN; i++)
            {
                // Calculate the ray's position based on its original and dart's position
                RCLCPP_INFO(this->get_logger(), "idx %d", j * RAY_LEN + i);

                vector_t ray = ray_values[j * RAY_LEN + i];
                double x = ray.x + pos_x;
                double y = ray.y + pos_y;
                double z = ray.z + pos_z;

                // Check bounds and record if within
                if ((-SIZE_X / 2 < x && x < SIZE_X / 2) &&
                    (-SIZE_Y / 2 < y && y < SIZE_Y / 2) &&
                    (-SIZE_Z / 2 < z && z < SIZE_Z / 2))
                {
                    pGrid->array[to1D(ray)] = 0;
                }
            }
        }

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;

        RCLCPP_INFO(this->get_logger(), "start: %0.3f %0.3f %0.3f", msg.start.position.x, msg.start.position.y, msg.start.position.z);
        RCLCPP_INFO(this->get_logger(), "target before shift: %0.3f %0.3f %0.3f", msg.target.position.x, msg.target.position.y, msg.target.position.z);
        requestMsg.start = {msg.start.position.x, msg.start.position.y, msg.start.position.z};
        requestMsg.target = {msg.target.position.x, msg.target.position.y, msg.target.position.z};

        // Go through each dart and if one is hitting the end effector, find the minimum shift needed to be applied to the end effector
        for (int i = 0; i < msg.dartlist.length; i++)
        {
            if (msg.dartlist.dart[i].effector)
            {
                Line temp;
                temp.point << msg.start.position.x, msg.start.position.y, msg.start.position.z;
                temp.direction = q2R(msg.start.orientation.x, msg.start.orientation.y, msg.start.orientation.z, msg.start.orientation.w).block(0, 2, 3, 1);
                requestMsg.target = vec_add(calculateMinShift(temp, msg.dartlist), requestMsg.target);
                break;
            }
        }
        RCLCPP_INFO(this->get_logger(), "target after shift: %0.3f %0.3f %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

        // requestMsg.target = {shift((requestMsg.target.x), SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.75 : requestMsg.target.z};

        // requestMsg.start = {shift((msg.start.position.x), SIZE_X), shift((msg.start.position.y), SIZE_Y), (msg.start.position.z <= 10.0) ? SIZE_Z * 0.75 : msg.start.position.z}; //{msg.start.position.x, msg.start.position.y, msg.start.position.z}

        prev_start = requestMsg.start;

        printf("requested start: %f %f %f\n", requestMsg.start.x, requestMsg.start.y, requestMsg.start.z);
        printf("requested target: %f %f %f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

        requestMsg.elbow_shift = 3;

        requestMsg.orientation = {msg.start.orientation.x, msg.start.orientation.y, msg.start.orientation.z, msg.start.orientation.w}; // 0.92, -0.38, 1.32E-12, 3.12E-12
        size_t packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        size_t msg_size = MSG_SIZE(msg_request_t) + packed_size * sizeof(uint32_t);
        printf("Packed Size: %ld\n", msg_size);

        long long request_time = UTCTimeMS();
        // if (!sent)
        // {
        RCLCPP_INFO(this->get_logger(), "not Sent");

        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, packed_size * sizeof(uint32_t), 0);

        RCLCPP_INFO(this->get_logger(), "Sent");

        // }
        // sent = true;

        // END Send Request

        printf("Request sent at %lld\n", request_time);
        printf("Took %lld ms to generate request\n", request_time - time_request_init);

        // WAIT for server responce

        // Server only responds with OK
        // @WARN UNIMPL

        msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));
        // Receive main message
        recv(soc, pResp, sizeof(msg_response_t), MSG_WAITALL);
        // Allocate and receive the path
        pResp->path = (rpose_t *)malloc(pResp->n_path * sizeof(rpose_t));
        recv(soc, pResp->path, pResp->n_path * sizeof(rpose_t), MSG_WAITALL);

        // long long responce_time = UTCTimeMS();

        RCLCPP_INFO(this->get_logger(), "response");

        matrix_msgs::msg::Searchresp response = matrix_msgs::msg::Searchresp();
        matrix_msgs::msg::Vector7 vec = matrix_msgs::msg::Vector7();
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest loop");
        // printf("Got to just before the loop.\n");

        for (int i = 0; i < pResp->n_path; i++)
        {
            for (int j = 0; j < 7; j++)
            {
                vec.q[j] = pResp->path[i].joints[j];
            }
            // RCLCPP_INFO(this->get_logger(), "assigned path to vector");
            response.path.push_back(vec);
        }
        // printf("Got to after the loop.\n");
        RCLCPP_INFO(this->get_logger(), "done");

        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest end loop");
        publisher_->publish(response);
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest published");

        // close(soc);
        grid_free(&pGrid);
        FREE(iteration_times);
        // RCLCPP_INFO(this->get_logger(), "Timer Search Reguest done");
    }
    // const Eigen::Vector3i to3D(unsigned int idx)
    // {
    //     int x, y, z;
    //     z = idx / (SIZE_X * SIZE_Y);
    //     idx -= (z * SIZE_X * SIZE_Y);
    //     y = idx / SIZE_X;
    //     x = idx % SIZE_X;
    //     Eigen::Vector3i res;
    //     res << x, y, z;
    //     return res;
    // }

    // based on the ith elbow position required, shift the elbow on the elbow circle.
    double elbow_shift(int i, double sf, unsigned int elbow_positions)
    { /*
       * _Summary_:
       *    This function determines the circular shift along the elbow circle.
       *
       * _Args_:
       *    i:      int representing the desired elbow position
       *    sf:     double representing the circular shift to the top position of the circle, where the elbow is at its highest. This is used as as reference point.
       *    elbow_positions:      unsigned int representing the total number of possible elbow positions
       *
       * _Returns_:
       *   elbow_shift: double representing the radial shift to the desired elbow position.
       */
        return (sf - ((1.5) / (elbow_positions - 2)) * (elbow_positions - 2 / 2 - i));
    }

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
    int to1D(vector_t t)
    {
        return (t.z * SIZE_X * SIZE_Y) + (t.y * SIZE_X) + t.x;
    }
    double shift(double num, int SIZE)
    {
        if (num < -(double)SIZE / 2)
            return -(double)SIZE / 2;
        else if (num > (double)SIZE / 2)
            return (double)SIZE / 2;
        else
            return num;
    }
    bool previous_request_check(vector_t prev, vector_t request)
    {
        if ((prev.x == request.x) && (prev.y == request.y) && (prev.z == request.z))

            return true;
        else
            return false;
    }

    rclcpp::Publisher<matrix_msgs::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<matrix_msgs::msg::Searchreq>::SharedPtr subscription_;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    Eigen::Vector3f blasterPos, blasterDir, vec_S_W;
    int soc;
    rclcpp::TimerBase::SharedPtr timer_;
    quaternion_t q;
    vector_t ray_values[RAY_LEN * 5]; // Assuming 5 darts
    vector_t prev_start = {-1, -1, -1};
    Eigen::Matrix4d T;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}