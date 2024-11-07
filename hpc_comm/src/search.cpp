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
            ray_points({msg.dartlist.dart[i].vel.x, msg.dartlist.dart[i].vel.y, msg.dartlist.dart[i].vel.z},
                       {msg.dartlist.dart[i].pos.x, msg.dartlist.dart[i].pos.y, msg.dartlist.dart[i].pos.z},
                       &ray_values[i * RAY_LEN], SIZE_X);
        }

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

        // Checks each dart in the list and checks if its within the bounds of the workspace.
        // Note: why is it checking above 0? shouldnt it be between the positive and negative half of the size
        for (int j = 0; j < msg.dartlist.length; j++)
        {
            for (int i = 0; i < RAY_LEN; i++)
            {
                if (
                    (ray_values[i * RAY_LEN].x + msg.dartlist.dart[j].pos.x / 100 < SIZE_X / 2) &&
                    (ray_values[i * RAY_LEN].x + msg.dartlist.dart[j].pos.x / 100 > SIZE_X / 2) &&
                    (ray_values[i * RAY_LEN].y + msg.dartlist.dart[j].pos.y / 100 < SIZE_Y / 2) &&
                    (ray_values[i * RAY_LEN].y + msg.dartlist.dart[j].pos.y / 100 > SIZE_Y / 2) &&
                    (ray_values[i * RAY_LEN].z + msg.dartlist.dart[j].pos.z / 100 < SIZE_Z / 2) &&
                    (ray_values[i * RAY_LEN].z + msg.dartlist.dart[j].pos.z / 100 > SIZE_Z / 2))
                {
                    pGrid->array[to1D(ray_values[i * RAY_LEN])] = 0;
                }
            }
        }

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;

        // Go through each dart and if one is hitting the end effector, find the minimum shift needed to be applied to the end effector
        for (int i = 0; i < msg.dartlist.length; i++)
        {
            if (msg.dartlist.dart[i].effector)
            {
                Line temp;
                temp.point << msg.start.position.x, msg.start.position.y, msg.start.position.z;
                temp.direction = q2R(msg.start.orientation.x, msg.start.orientation.y, msg.start.orientation.z, msg.start.orientation.w).block(0, 2, 3, 1);

                requestMsg.target = vec_add(calculateMinShift(temp, msg.dartlist), requestMsg.target);
            }
            requestMsg.target = {shift((requestMsg.target.x), SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.75 : requestMsg.target.z};
        }

        requestMsg.start = {shift((msg.start.position.x), SIZE_X), shift((msg.start.position.y), SIZE_Y), (msg.start.position.z <= 10.0) ? SIZE_Z * 0.75 : msg.start.position.z}; //{msg.start.position.x, msg.start.position.y, msg.start.position.z}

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
        send(soc, &requestMsg, sizeof(msg_request_t), 0);
        send(soc, requestMsg.packed_grid, packed_size * sizeof(uint32_t), 0);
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

    rclcpp::Publisher<matrix_msgs::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<matrix_msgs::msg::Searchreq>::SharedPtr subscription_;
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
    vector_t ray_values[RAY_LEN * 5]; // Assuming 5 darts
    vector_t prev_start = {-1, -1, -1};
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}