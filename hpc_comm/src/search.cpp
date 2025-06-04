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
#define ELBOW_POSITIONS 16U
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

        tf2_timer_ = this->create_wall_timer(
            1ms, std::bind(&SearchNode::tf2_timer_callback, this));

        publisher_ = this->create_publisher<matrix_msgs::msg::Searchresp>("Search_Response", 1);

        joint_subscription_ = this->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", 1, std::bind(&SearchNode::joint_request, this, std::placeholders::_1));

        subscription_ = this->create_subscription<matrix_msgs::msg::Searchreq>(
            "Search_Request", 1, std::bind(&SearchNode::update_request, this, std::placeholders::_1));

        // marker_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker_array", 1);

        geometry_msgs::msg::TransformStamped t;

        std::this_thread::sleep_for(5s);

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
        // RCLCPP_INFO(this->get_logger(), "Transform: w=%.3f, x=%.3f, y=%.3f, z=%.3f", t.transform.rotation.w, t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z);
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

        start_pos = (vector_t){(saved_request.start.position.x), (saved_request.start.position.y), (saved_request.start.position.z)};
        start_ori = (quaternion_t){(saved_request.start.orientation.x), (saved_request.start.orientation.y), (saved_request.start.orientation.z),(saved_request.start.orientation.w)};
        RCLCPP_INFO(this->get_logger(), "Saved Request Position: x=%.3f, y=%.3f, z=%.3f", saved_request.start.position.x, saved_request.start.position.y, saved_request.start.position.z);

        // RCLCPP_INFO(this->get_logger(), "Saved Request Orientation: w=%.3f, x=%.3f, y=%.3f, z=%.3f", saved_request.start.orientation.w, saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z);
        // RCLCPP_INFO(this->get_logger(), "updated start pose");

        // Timer to test search requests to HPC

        // set_target_loc();
        // timer_ = this->create_wall_timer(
        //     3000ms, std::bind(&SearchNode::update_timer, this));

        // RCLCPP_INFO(this->get_logger(), "INIT");
    }

private:
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }

    void ray_points(vector_t acc, vector_t vel, vector_t pos, vector_t *ray_vals)
    {
        double dt = 1 / 7;
        for (int i = 0; i < RAY_LEN; i++)
        {
            ray_vals[i] = vec_add(vec_mult(i, vel), pos);
        }
        return;
    }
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

    // Function to calculate the shortest displacement vector between two lines
    Vector3d shortestDisplacementBetweenLines(const Line &line1, const Line &line2)
    {
        Vector3d p1 = line1.point;
        Vector3d p2 = line2.point;
        Vector3d dee1 = line1.direction.normalized();
        Vector3d dee2 = line2.direction.normalized();

        Vector3d r = p2 - p1;
        double d1d2 = dee1.dot(dee2);
        double denom = 1 - d1d2 * d1d2;

        if (std::abs(denom) < 1e-10)
        {
            // Lines are parallel, return the perpendicular displacement
            return r - r.dot(dee1) * dee1;
        }

        double t1 = (r.dot(dee1) - r.dot(dee2) * d1d2) / denom;
        double t2 = (r.dot(dee2) - r.dot(dee1) * d1d2) / denom;

        Vector3d closestPointLine1 = p1 + t1 * dee1;
        Vector3d closestPointLine2 = p2 + t2 * dee2;

        return closestPointLine2 - closestPointLine1;
    }
    // Function to calculate the minimum shift required to avoid obstacles
    vector_t calculateMinShift(const Line &endEffector, const matrix_msgs::msg::Dartlist &dartlist)
    {
        auto start_time = std::chrono::high_resolution_clock::now();
        Vector3d minShift = Vector3d::Zero();
        double minDistance = std::numeric_limits<double>::infinity();

        for (int i = 0; i < dartlist.length; i++)
        {
            Line obstacle;
            // convert from mocap base to robot base
            Eigen::Vector4d temp = T * Eigen::Vector4d(
                                           dartlist.dart[i].pos.x,
                                           dartlist.dart[i].pos.y,
                                           dartlist.dart[i].pos.z,
                                           1.0);

            Eigen::Vector3d temp2 = rot * Eigen::Vector3d(
                                              dartlist.dart[i].vel.x,
                                              dartlist.dart[i].vel.y,
                                              dartlist.dart[i].vel.z);
            temp2.normalize();

            RCLCPP_INFO(this->get_logger(), "dart dir: %0.3f, %0.3f, %0.3f", temp2(0), temp2(1), temp2(2));

            obstacle.point << temp(0), temp(1), temp(2);
            obstacle.direction << temp2(0), temp2(1), temp2(2);
            // Vector3d pos(dartlist.dart[i].pos.x, dartlist.dart[i].pos.y, dartlist.dart[i].pos.z);
            // Vector3d vel(dartlist.dart[i].vel.x, dartlist.dart[i].vel.y, dartlist.dart[i].vel.z);
            // Vector3d acc(dartlist.dart[i].acc.x, dartlist.dart[i].acc.y, dartlist.dart[i].acc.z);

            // Vector3d shift = shortestVectorParabolaLine(pos, vel, acc, endEffector);
            // Vector3d shift = shortestDisplacementBetweenLines(endEffector, obstacle);
            Vector3d shift = endEffector.direction.cross(obstacle.direction);
            double distance = shift.norm();

            // Update minimum shift if this obstacle is closer
            if (distance < minDistance)
            {
                minDistance = distance;
                minShift = shift;
            }
        }
        auto end_time = std::chrono::high_resolution_clock::now();
        auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "calculateMinshift Time taken: %lld microseconds", duration.count());
        // should give us a direction, but how much of that direciton? use a scalar of 5 cm
        minShift.normalize();
        RCLCPP_INFO(this->get_logger(), "Minimum Shift: %0.3f, %0.3f, %0.3f", minShift(0), minShift(1), minShift(2));
        const int shift = 10;
        // convert from m to cm
        return (vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)};
    }
    void joint_request(const sensor_msgs::msg::JointState &msg)
    {
        joints = msg;
    }

    void update_request(const matrix_msgs::msg::Searchreq &msg)
    {
        // RCLCPP_INFO(this->get_logger(), "update request");

        // this function updates saved search request and then performs a search request
        saved_request = msg;

        search_request();
    }

    void update_timer()
    {
        RCLCPP_INFO(this->get_logger(), "update timer");
        set_target_loc();
        flip = !flip;
        // RCLCPP_INFO(this->get_logger(), "flip status: %s", flip ? "true" : "false");
        // saved_request.dartlist = {}; // empty dartlist so it forgets any old darts
        search_request();
    }
    // this function sets the target location
    void set_target_loc()
    {
        RCLCPP_INFO(this->get_logger(), "set target loc");

        if (flip)
            target_loc = {30.0, -20.0, 50.0};
        else if (!flip)
            target_loc = {30.0, 20.0, 50.0};
    }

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

    vector_t shiftEE(vector_t &EE, vector_t &dir,bool backwards)
    {
        Eigen::Vector3d EE_temp(EE.x, EE.y, EE.z);
        EE_temp.normalize();
        Eigen::Vector3d dir_temp(dir.x, dir.y, dir.z);
        dir_temp.normalize();
        // Vector3d temp2 = rot * dir_temp;
        Vector3d minShift = EE_temp.cross(dir_temp);
        // printf("temp is %f %f %f", temp.x, temp.y, temp.z);
        // RCLCPP_INFO(this->get_logger(), "temp is %f %f %f", temp.x, temp.y, temp.z);
        minShift.normalize();
        const int shift = 10;

        if(backwards){ return vec_sub(EE,(vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});}
        else {return vec_add(EE,(vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});}

        
    }

    void search_request()
    {
        // if ((sent_req_flag))
        //     return;
        auto start_time = std::chrono::high_resolution_clock::now();

        // RCLCPP_INFO(this->get_logger(), "Begin DART INFO");
        // RCLCPP_INFO(this->get_logger(), "LENGTH %d", saved_request.dartlist.length);

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        // memset(pGrid->array, 1, sizeof(pGrid->array));

        // RCLCPP_INFO(this->get_logger(), "GRID SET");

        // /****************** BEGIN GET DART INFO *********************/
        // for (int i = 0; i < saved_request.dartlist.length; i++)
        // {
        //     Eigen::Vector4d shift_pos = T * Eigen::Vector4d(
        //                                         saved_request.dartlist.dart[i].pos.x, saved_request.dartlist.dart[i].pos.y, saved_request.dartlist.dart[i].pos.z, 1);
        //     // RCLCPP_INFO(this->get_logger(), "shift_pos SET");

        //     Eigen::Vector3d shift_vel = rot * Eigen::Vector3d(
        //                                           saved_request.dartlist.dart[i].vel.x, saved_request.dartlist.dart[i].vel.y, saved_request.dartlist.dart[i].vel.z);
        //     shift_vel.normalize();

        //     Eigen::Vector3d shift_acc = rot * Eigen::Vector3d(
        //                                           saved_request.dartlist.dart[i].acc.x, saved_request.dartlist.dart[i].acc.y, saved_request.dartlist.dart[i].acc.z);
        //     shift_acc.normalize();

        //     // RCLCPP_INFO(this->get_logger(), "shift_vel SET");

        //     // Pass a pointer to the starting slot of this dart’s rays in ray_values
        //     // Multiply by 100 because we want voxels in terms of cm, and the position of the darts in the dartlist is in m
        //     ray_points(
        //         {shift_acc(0), shift_acc(1), shift_acc(2)},
        //         {shift_vel(0), shift_vel(1), shift_vel(2)},
        //         {shift_pos(0) * 100, shift_pos(1) * 100, shift_pos(2) * 100},
        //         &ray_values[i * RAY_LEN]);
        //     // RCLCPP_INFO(this->get_logger(), "ray points");

        //     for (int j = 0; j < RAY_LEN; j++)
        //     {
        //         vector_t val = ray_values[i * RAY_LEN + j];
        //         // Skip if the voxel is outside bounds
        //         if (val.x < -SIZE_X / 2 || val.x > SIZE_X / 2 || val.y < -SIZE_Y / 2 || val.y > SIZE_Y / 2 || val.z < 0 || val.z > SIZE_Z)
        //             continue;
        //         pGrid->array[to1D(val)] = 0;
        //     }
        // }
        // auto end_dart_time = std::chrono::high_resolution_clock::now();
        // auto dart_duration = std::chrono::duration_cast<std::chrono::microseconds>(end_dart_time - start_time);
        // // RCLCPP_INFO(this->get_logger(), "Dart Time taken: %lld microseconds", dart_duration.count());
        // // RCLCPP_INFO(this->get_logger(), "DART INFO");

        // /****************** END GET DART INFO *********************/

        /****************** BEGIN GET BLASTER INFO *********************/
        vector_t ray_values[RAY_LEN]; // 6 metres
        // RCLCPP_INFO(this->get_logger(), "blaster before");

        ray_points(ray_orientation, ray_origin, &ray_values[0]);
        int counter = 0;
        for (int i = 0; i < RAY_LEN; i++)
        {
            vector_t val = to_nearest_voxel(ray_values[i]);
            cartesian_t temp=idx_shift(val);
            if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2)-1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2)-1 || val.z < 0 || val.z > SIZE_Z-1)
                continue;
            {
                // RCLCPP_INFO(this->get_logger(), "elem %d before shift: %0.1f %0.1f %0.1f after shift: %0.1f %0.1f %0.1f | %0.1f %0.1f %0.1f", counter, val.x, val.y, val.z, temp.x,temp.y,temp.z,to3D(to1D(val)).x, to3D(to1D(val)).y, to3D(to1D(val)).z);
                // RCLCPP_INFO(this->get_logger(), "vector %0.1f %0.1f %0.1f ",val.x,val.y,val.z);

                pGrid->array[grid_robot_position_to_index(val,pGrid->max)] = 0;
                // RCLCPP_INFO(this->get_logger(), "array elem %d %0.1f %0.1f %0.1f", to1D(ray_values[i]), to3D(to1D(val)).x, to3D(to1D(val)).y, to3D(to1D(val)).z);

                counter++;
            }
        }
        // constant points for testing
        for (int x = 28; x <= 32; x++) {
            for(int y=-5;y<=5;y++){
                for (int z = 45; z <= 55; z++) {
                    pGrid->array[grid_robot_position_to_index((vector_t){(double)x, (double)y, (double)z},pGrid->max)] = 0;
                }
            }

        }
        // RCLCPP_INFO(this->get_logger(), "counter: %d", counter);

        // RCLCPP_INFO(this->get_logger(), "blaster after");

        /****************** END GET BLASTER INFO *********************/

        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;

        requestMsg.start = (vector_t){round(saved_request.start.position.x), round(saved_request.start.position.y), round(saved_request.start.position.z)};
        // RCLCPP_INFO(this->get_logger(), "Request Start Orientation: w=%.3f, x=%.3f, y=%.3f, z=%.3f", saved_request.start.orientation.w, saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z);

        // set requestMsg = target_loc when the timer is active, otherwise...
        // requestMsg.target = target_loc;

        // ...use the old request used to keep end effector in place
        requestMsg.target = requestMsg.start;

        // RCLCPP_INFO(this->get_logger(), "target: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

        memcpy(requestMsg.q, joints.position.data(), 7 * sizeof(double));
        // Clamp q[0] to -3pi/4 - 3pi/4 for elbow positions
        requestMsg.q[0] = std::max(-3 * M_PI_4, std::min(requestMsg.q[0], 3 * M_PI_4));
        // RCLCPP_INFO(this->get_logger(), "sent_req_flag: %s", sent_req_flag ? "true" : "false");

        // if ((!is_previous_request(prev_start, requestMsg.start, prev_q, requestMsg.q)) && (!sent_req_flag))
        {
            // RCLCPP_INFO(this->get_logger(), "start: %0.3f, %0.3f, %0.3f", requestMsg.start.x, requestMsg.start.y, requestMsg.start.z);

            // RCLCPP_INFO(this->get_logger(), "Previous request: x=%0.3f, y=%0.3f, z=%0.3f", prev_start.x, prev_start.y, prev_start.z);

            // // Go through each dart and if one is hitting the end effector, find the minimum shift needed to be applied to the end effector
            // for (int i = 0; i < saved_request.dartlist.length; i++)
            // {
            //     if (saved_request.dartlist.dart[i].effector)
            //     {
            //         Line temp;
            //         // convert to m to match darts
            //         temp.point << saved_request.start.position.x / 100, saved_request.start.position.y / 100, saved_request.start.position.z / 100;
            //         temp.point.normalize();
            //         // RCLCPP_INFO(this->get_logger(), "Old target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

            //         temp.direction = q2R(saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w).block(0, 2, 3, 1);
            //         // RCLCPP_INFO(this->get_logger(), "EE dir: %0.3f, %0.3f, %0.3f", temp.direction(0), temp.direction(1), temp.direction(2));
            //         Eigen::Vector3d dart;
            //         dart << saved_request.dartlist.dart[i].vel.x, saved_request.dartlist.dart[i].vel.y, saved_request.dartlist.dart[i].vel.z;
            //         dart.normalize();

            //         requestMsg.target = vec_add(calculateMinShift(temp, saved_request.dartlist), requestMsg.target);
            //         // RCLCPP_INFO(this->get_logger(), "New target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);
            //         break;
            //     }
            // }

            if (saved_request.effector) //&& (requestMsg.start.x == requestMsg.target.x) && (requestMsg.start.y == requestMsg.target.y) && (requestMsg.start.z == requestMsg.target.z) == 0)
            {
                RCLCPP_INFO(this->get_logger(), "shifting EE!");

                requestMsg.target = shiftEE(requestMsg.target, ray_orientation, (requestMsg.target.x>0)||(requestMsg.target.y<0));
                requestMsg.target = {shift(requestMsg.target.x, SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.5 : requestMsg.target.z};
                // printf("target is now %f %f %f\n", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);
            }
            else
            {
                // requestMsg.target = {shift(round(msg.target.position.x), SIZE_X), shift(round(msg.target.position.y), SIZE_Y), (shift(round(msg.target.position.z), SIZE_Z) <= 10.0) ? SIZE_Z * 0.75 : (shift(round(msg.start.position.z), SIZE_Z))};
                requestMsg.target = {shift((requestMsg.target.x), SIZE_X), shift((requestMsg.target.y), SIZE_Y), (requestMsg.target.z <= 10.0) ? SIZE_Z * 0.75 : requestMsg.target.z};
                requestMsg.target.z>=SIZE_Z-1 ? requestMsg.target.z=SIZE_Z-2 : requestMsg.target.z;
            }

            // round target to nearest whole number
            requestMsg.target.x = round(requestMsg.target.x);
            requestMsg.target.y = round(requestMsg.target.y);
            requestMsg.target.z = round(requestMsg.target.z);
            // RCLCPP_INFO(this->get_logger(), "target is now %f %f %f\n", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

            RCLCPP_INFO(this->get_logger(), "target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

            // requestMsg.elbow_shift = calculateElbowID(requestMsg.start);
            requestMsg.elbow_shift = round((2 * (requestMsg.q[0] + 3 * M_PI_4) / (3 * M_PI)) * ELBOW_POSITIONS);

            // RCLCPP_INFO(this->get_logger(), "Request Joint 0: %0.3f", requestMsg.q[0]);

            // RCLCPP_INFO(this->get_logger(), "estimated elbow: %d", requestMsg.elbow_shift);

            requestMsg.orientation = start_ori;//{saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w}; // 0.92, -0.38, 1.32E-12, 3.12E-12
            // RCLCPP_INFO(this->get_logger(), "Request Orientation: w=%.3f, x=%.3f, y=%.3f, z=%.3f", requestMsg.orientation.w, requestMsg.orientation.x, requestMsg.orientation.y, requestMsg.orientation.z);
            size_t packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
            size_t msg_size = MSG_SIZE(msg_request_t) + packed_size * sizeof(uint32_t);
            // printf("Packed Size: %ld\n", msg_size);

            // RCLCPP_INFO(this->get_logger(), "SENDING TO CLUSTER");
            auto send_end_time = std::chrono::high_resolution_clock::now();
            auto send_duration = std::chrono::duration_cast<std::chrono::microseconds>(send_end_time - start_time);
            // RCLCPP_INFO(this->get_logger(), "Time taken to send: %lld microseconds", send_duration.count());

            msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));

            prev_start = requestMsg.start;
            memcpy(prev_q, requestMsg.q, 7 * sizeof(double));
            send(soc, &requestMsg, sizeof(msg_request_t), 0);
            send(soc, requestMsg.packed_grid, packed_size * sizeof(uint32_t), 0);
            // for (int i = 0; i < packed_size; i++) {
            //     RCLCPP_INFO(this->get_logger(), "Packed Grid Element %ld: %u", i, requestMsg.packed_grid[i]);
            // }
            sent_req_flag = true;
            // RCLCPP_INFO(this->get_logger(), "sent to cluster");

            // END Send Request
            FREE(requestMsg.packed_grid);
            // printf("Request sent_req_flag at %lld\n", request_time);
            // printf("Took %lld ms to generate request\n", request_time - time_request_init);

            // WAIT for server responce

            // Server only responds with OK
            // @WARN UNIMPL

            // Receive main message
            // RCLCPP_INFO(this->get_logger(), "receive main msg");
            recv(soc, pResp, sizeof(msg_response_t), MSG_WAITALL);

            // Allocate and receive the path
            pResp->path = (rpose_t *)malloc(pResp->n_path * sizeof(rpose_t));
            ssize_t receive = recv(soc, pResp->path, pResp->n_path * sizeof(rpose_t), MSG_WAITALL);
            matrix_msgs::msg::Vector7 vec = matrix_msgs::msg::Vector7();
            matrix_msgs::msg::Searchresp response = matrix_msgs::msg::Searchresp();

            if ((receive != -1) && (receive != 0))
            {
                // RCLCPP_INFO(this->get_logger(), "path length: %d", pResp->n_path);

                for (int i = 0; i < pResp->n_path; i++)
                {
                    for (int j = 0; j < 7; j++)
                    {
                        vec.q[j] = pResp->path[i].joints[j];
                    }
                    RCLCPP_INFO(this->get_logger(), "response : %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", vec.q[0], vec.q[1], vec.q[2], vec.q[3], vec.q[4], vec.q[5], vec.q[6]);

                    // // RCLCPP_INFO(this->get_logger(), "assigned path to vector");
                    response.path.push_back(vec);
                }
            }

            // long long responce_time = UTCTimeMS();

            // RCLCPP_INFO(this->get_logger(), "response");

            // // printf("Got to just before the loop.\n");

            // // printf("Got to after the loop.\n");
            sent_req_flag = false;

            // SEND PATH TO CONTROLLER
            publisher_->publish(response);
            FREE(pResp->path);
            FREE(pResp);
        }

        // if (sent_req_flag)
        //     close(soc);
        // grid_free(&pGrid);
        // FREE(iteration_times);

        auto end_time = std::chrono::high_resolution_clock::now();
        // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - send_end_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken to get response: %lld microseconds", duration.count());

        // duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken: %lld microseconds", duration.count());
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
    cartesian_t idx_shift(vector_t s)
    {
        return (cartesian_t){(int)s.x + SIZE_X / 2, (int)s.y + SIZE_Y / 2,(int) s.z};
    }
    int to1D(vector_t s)
    {
        cartesian_t t=idx_shift(s);
        return (t.z * SIZE_X * SIZE_Y) + (t.y * SIZE_X) + t.x;
    }
    const vector_t to3D(int idx)
    {
        int x, y, z;
        z = idx / (SIZE_X * SIZE_Y);
        idx -= (z * SIZE_X * SIZE_Y);
        y = idx / SIZE_X;
        x = idx % SIZE_X;
        vector_t res = {x, y, z};
        return res;
    }
    double shift(double num, int SIZE)
    {
        if (num < -1*(double){SIZE} / 2)
            return -1*(double){SIZE} / 2;
        else if (num > (double){SIZE} / 2)
            return (double){SIZE} / 2;
        else
            return num;
    }
    bool is_previous_request(vector_t prev, vector_t request, const double *prev_joint, const double *curr_joint)
    {
        double distance = sqrt(pow(prev.x - request.x, 2) +
                               pow(prev.y - request.y, 2) +
                               pow(prev.z - request.z, 2));

        // check if the joint starting positions are the same
        bool joints_match = true;
        for (int i = 0; i < 7; i++)
        {
            if (std::fabs(prev_joint[i] - curr_joint[i]) > M_PI_4 / 8)
            {
                joints_match = false;
                break; // exit early
            }
        }

        if (distance <= 1.0 && joints_match)
        {
            RCLCPP_INFO(this->get_logger(), "Denied: Previous request: x=%0.3f, y=%0.3f, z=%0.3f", prev_start.x, prev_start.y, prev_start.z);

            return true;
        }

        return false;
    }

    rclcpp::Publisher<matrix_msgs::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<matrix_msgs::msg::Searchreq>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    // rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
    std::chrono::time_point<std::chrono::high_resolution_clock> global_start_time;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    int soc;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr tf2_timer_;

    quaternion_t q;
    vector_t ray_values[RAY_LEN * 5]; // Assuming 5 darts
    vector_t prev_start = {-1, -1, -1};
    double prev_q[7] = {0, 0, 0, 0, 0, 0, 0};
    vector_t target_loc;
    vector_t start_pos;
    quaternion_t start_ori;
    Eigen::Matrix4d T;
    Eigen::Matrix3d rot;
    bool sent_req_flag = false;
    bool flip = false; // boolean to decide if target should be left or right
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