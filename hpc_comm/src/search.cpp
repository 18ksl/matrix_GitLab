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
        RCLCPP_INFO(this->get_logger(), "Saved Request Position: x=%.3f, y=%.3f, z=%.3f", saved_request.start.position.x, saved_request.start.position.y, saved_request.start.position.z);

        // RCLCPP_INFO(this->get_logger(), "Saved Request Orientation: w=%.3f, x=%.3f, y=%.3f, z=%.3f", saved_request.start.orientation.w, saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z);
        // RCLCPP_INFO(this->get_logger(), "updated start pose");

        // Timer to test search requests to HPC

        set_target_loc();
        // timer_ = this->create_wall_timer(
        //     5000ms, std::bind(&SearchNode::update_timer, this));

        // RCLCPP_INFO(this->get_logger(), "INIT");
    }

private:
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }

    void ray_points(vector_t acc, vector_t vel, vector_t pos, vector_t *ray_vals)
    {
        double dt=1/7;
        for (int i = 0; i < RAY_LEN; i++)
        {
            ray_vals[i] = vec_add(vec_mult(i, vel), pos);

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
    // int calculateElbowID(vector_t vec_B_EE)
    // {
    //     geometry_msgs::msg::TransformStamped t;
    //     double sum_err[ELBOW_POSITIONS];
    //     memset(sum_err, 0, sizeof(sum_err)); // set everything to 0
    //     // while (!tf_buffer_->canTransform("panda_link1", "panda_link5", tf2::TimePointZero, 0ms) && rclcpp::ok())
    //     // {
    //     // }
    //     // get transform between wrist and shoulder
    //     try
    //     {
    //         t = tf_buffer_->lookupTransform("panda_link1", "panda_link5", tf2::TimePoint(), 0ms);
    //     }
    //     catch (const tf2::TransformException &ex)
    //     {
    //         RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
    //                     ex.what());
    //     }
    //     // set vector and quaternion for current position
    //     vector_t vec_S_W = {t.transform.translation.x * 100,
    //                         t.transform.translation.y * 100,
    //                         t.transform.translation.z * 100};
    //     quaternion_t quat = {t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w};
    //     vector_t orientation_z = get_rotation_matrix_z(quat);
    //     // if (isCollinear_z_threshold(orientation_z, 0.01))
    //     // {
    //     //     RCLCPP_INFO(this->get_logger(), "COLINEAR POSE ESTIMATE");

    //     //     double L3 = vec_norm(vec_S_W);

    //     //     double sf = -atan((vec_S_W.x * L3) / (vec_S_W.y * vec_S_W.z));

    //     //     for (int i = 0; i < ELBOW_POSITIONS; i++)
    //     //     {
    //     //         double estimated_state[7];
    //     //         vector_t vec_S_W = get_wrist_position(vec_B_EE, quat);

    //     //         if (vec_S_W.y == 0)
    //     //             vec_S_W.y += 0.000001;
    //     //         if (vec_S_W.z == 0)
    //     //             vec_S_W.z += 0.000001;

    //     //         // assign the wrist position to the solution
    //     //         // TODO add in colinearity clause

    //     //         // length of the vector between the shoulder gimbal and wrist gimbal
    //     //         double L3 = vec_norm(vec_S_W);

    //     //         // angle between the elbow shoulder and wrist
    //     //         double angle_EWS = acos(((L2 * L2) + (L3 * L3) - (L1 * L1)) / (2 * L2 * L3));

    //     //         double angle_ESW = acos((L1 * L1 + L3 * L3 - L2 * L2) / (2 * L1 * L3));

    //     //         double angle_SEW = M_PI - (angle_ESW + angle_EWS);

    //     //         // ---------- JOINT 4 ----------
    //     //         estimated_state[3] = -2 * M_PI + angle_SEW + atan2f(d3, a4) + atan2f(d5, a4);

    //     //         // let a be the radius of the circle that the elbow moves along
    //     //         double a = L1 * L1 - 0.25 * (L3 + ((L1 * L1 - L2 * L2) / (L3))) * (L3 + ((L1 * L1 - L2 * L2) / (L3)));
    //     //         a = sqrt(a);
    //     //         vector_t u = (vector_t){1, 0, -vec_S_W.x / vec_S_W.z};

    //     //         double t = elbow_shift_jose(i, sf, ELBOW_POSITIONS);

    //     //         // ---------- JOINT 5 ----------
    //     //         estimated_state[4] = get_joint5_angle(vec_B_EE, vec_S_W, quat, t);

    //     //         // ---------- JOINT 6 ----------
    //     //         estimated_state[5] = get_joint6_angle(vec_B_EE, vec_S_W, quat, t);

    //     //         // circle h(t) that contains the intersection between the shoulder and wrist spheres, also add in the offset from the base to the z coord
    //     //         vector_t h = elbow_h(vec_S_W, t);

    //     //         // ---------- JOINT 7 ----------

    //     //         estimated_state[6] = -M_PI_4;

    //     //         // ---------- JOINT 5 ----------
    //     //         // z direction of elbow joint
    //     //         vector_t dh = elbow_hp(vec_S_W, t);

    //     //         // add back the constant value to derivative
    //     //         dh = vec_normalize(dh);
    //     //         dh = (vector_t){dh.x, dh.y, dh.z};

    //     //         // ---------- JOINT 1 ,2 & 3 ----------

    //     //         // Create new basis
    //     //         vector_t F = {(1 / L1) * (h.x), (1 / L1) * (h.y), (1 / L1) * (h.z)};
    //     //         vector_t T = {(1 / a) * (dh.x), (1 / a) * (dh.y), (1 / a) * (dh.z)};
    //     //         T = vec_normalize(T);
    //     //         vector_t N = vec_cross(F, T);
    //     //         // negative cross product
    //     //         N = (vector_t){-N.x, -N.y, -N.z};
    //     //         N = vec_normalize(N);
    //     //         vector_t s = {L1 * F.x + a4 * N.x,
    //     //                       L1 * F.y + a4 * N.y,
    //     //                       L1 * F.z + a4 * N.z};
    //     //         s = vec_normalize(s);
    //     //         estimated_state[0] = atan(s.y / s.x);
    //     //         estimated_state[1] = -acos(s.z);

    //     //         vector_t g = {s.y, -s.x, 0};
    //     //         g = vec_normalize(g);
    //     //         estimated_state[2] = acos(-vec_dot(g, T));

    //     //         if (vec_dot(T, g) <= -1)
    //     //             estimated_state[2] = acos(1);
    //     //         else if (vec_dot(T, g) >= 1)
    //     //             estimated_state[2] = acos(1);

    //     //         for (int j = 0; j < 6; j++)
    //     //         {
    //     //             if (j < 3)
    //     //             {
    //     //                 sum_err[i] += abs(joints.position[j] - estimated_state[j]);
    //     //             }
    //     //             else
    //     //             {
    //     //                 sum_err[i] += 0.5 * abs(joints.position[j] - estimated_state[j]);
    //     //             }
    //     //         }
    //     //     }
    //     // }
    //     // else
    //     {
    //         // RCLCPP_INFO(this->get_logger(), "NON COLINEAR POSE ESTIMATE");

    //         vector_t qet = vec_sub(vec_mult(-FRANKA_df, orientation_z), vec_B_EE);
    //         vector_t eta = get_eta_vector(vec_B_EE, qet); // is e, endt?? and is o, qet?? gonna assume so but idk goddamit jose
    //         vector_t eps = get_epsilon_vector(orientation_z, eta);

    //         double L3 = vec_norm(vec_S_W);
    //         // find current top position
    //         double sf = -atan((vec_S_W.x * L3) / (vec_S_W.y * vec_S_W.z));

    //         // loop through all possible elbow positions and calculate error between each state and curren joint config
    //         for (int i = 0; i < ELBOW_POSITIONS; i++)
    //         {
    //             double estimated_state[7];
    //             double t = elbow_shift(i, sf, ELBOW_POSITIONS);
    //             // circle h(t) that contains the intersection between the shoulder and wrist spheres, also add in the offset from the base to the z coord
    //             vector_t h = elbow_h(vec_S_W, t);

    //             // // assign elbow position to solution
    //             // soln->elbow = h;

    //             // z direction of elbow joint
    //             vector_t dh = elbow_hp(vec_S_W, t);

    //             // radius
    //             double a = intersection_radius(vec_S_W);

    //             // add back the constant value to derivative
    //             dh = vec_normalize(dh);
    //             dh = (vector_t){dh.x, dh.y, dh.z};

    //             // Create new basis
    //             vector_t F = {(1 / d3) * (h.x), (1 / d3) * (h.y), (1 / d3) * (h.z)};
    //             vector_t T = {(1 / a) * (dh.x), (1 / a) * (dh.y), (1 / a) * (dh.z)};

    //             // for theta 6
    //             //  u and v
    //             vector_t u_hat = toCartesian(vec_add(toSpherical(orientation_z), (vector_t){0, M_PI_2, 0}));
    //             vector_t v_hat = vec_cross(orientation_z, u_hat);
    //             vector_t w_curve_hat = vec_normalize(vec_add(vec_add(vec_mult(a7 * (cos(t)), u_hat), vec_mult(a7 * sin(t), v_hat)), qet));
    //             // f_hat
    //             // vector_t f_hat = vec_normalize(vec_sub(vec_mult(t, vec_normalize(F)), w_curve_hat));
    //             vector_t f_hat = vec_normalize(vec_sub((vec_normalize(F)), w_curve_hat));

    //             // L_hat
    //             vector_t L_hat = vec_cross((vec_normalize(T)), f_hat);

    //             // calculate Sw
    //             vector_t sw = vec_mult(((L2) / sqrt(d5 * d5 + a4 * a4)), vec_add(vec_mult(L2, f_hat), vec_mult(a4, L_hat)));

    //             // Joint 5
    //             estimated_state[4] = acos(-vec_dot((vec_normalize(T)), vec_normalize(eps))); // from eps

    //             // Joint 6
    //             estimated_state[5] = acos(vec_dot(vec_mult(1 / L2, vec_normalize(sw)), vec_normalize(orientation_z)));

    //             // angle between the elbow shoulder and wrist
    //             double angle_EWS = acos(((L2 * L2) + (L3 * L3) - (L1 * L1)) / (2 * L2 * L3));

    //             double angle_ESW = acos((L1 * L1 + L3 * L3 - L2 * L2) / (2 * L1 * L3));

    //             double angle_SEW = M_PI - (angle_ESW + angle_EWS);

    //             // ---------- JOINT 4 ----------
    //             estimated_state[3] = -2 * M_PI + angle_SEW + atan2(d3, a4) + atan2(d5, a4);

    //             // ---------- JOINT 7 ----------
    //             // linearly independent, relies on end effector attachment (gripper)
    //             estimated_state[6] = M_PI_4;

    //             // ---------- JOINT 1 ,2 & 3 ----------

    //             T = vec_normalize(T);
    //             vector_t N = vec_cross(F, T);
    //             // negative cross product
    //             N = (vector_t){-N.x, -N.y, -N.z};
    //             N = vec_normalize(N);
    //             vector_t s = {d3 * F.x + a4 * N.x,
    //                           d3 * F.y + a4 * N.y,
    //                           d3 * F.z + a4 * N.z};
    //             s = vec_mult(1 / (L1 * L1 + a4 * a4), s);
    //             // s = vec_normalize(s);
    //             estimated_state[0] = atan(s.y / s.x);
    //             // RCLCPP_INFO(this->get_logger(), "%d s.z : %0.5f", i, s.z);

    //             estimated_state[1] = -acos(s.z / vec_norm(s));

    //             vector_t g = {s.y, -s.x, 0};
    //             g = vec_normalize(g);

    //             estimated_state[2] = acos(-vec_dot(T, g));

    //             if (vec_dot(T, g) <= -1)
    //                 estimated_state[2] = acos(1);
    //             else if (vec_dot(T, g) >= 1)
    //                 estimated_state[2] = acos(1);

    //             // printf("arcos of dot: %0.5f\n", acos(vec_dot(T, g)));
    //             // RCLCPP_INFO(this->get_logger(), "arccos of %d dot is %0.5f", i, vec_dot(T, g));

    //             // RCLCPP_INFO(this->get_logger(), "estimated pos: i is %d, %0.5f,%0.5f,%0.5f,%0.5f,%0.5f,%0.5f", i, estimated_state[0], estimated_state[1], estimated_state[2], estimated_state[3], estimated_state[4], estimated_state[5]);

    //             // find error between estimated state and current posn, excluding joint 7 because it is constant

    //             for (int j = 0; j < 6; j++)
    //             {
    //                 if (j < 3)
    //                 {
    //                     sum_err[i] += abs(joints.position[j] - estimated_state[j]);
    //                 }
    //                 else
    //                 {
    //                     sum_err[i] += 0.5 * abs(joints.position[j] - estimated_state[j]);
    //                 }
    //             }
    //         }
    //     }
    //     // find minimum value in array
    //     int idx = 0;
    //     // RCLCPP_INFO(this->get_logger(), "sum err at %d is %f", idx, sum_err[idx]);

    //     double min_value = sum_err[0];
    //     for (int i = 1; i < ELBOW_POSITIONS; i++)
    //     {
    //         // RCLCPP_INFO(this->get_logger(), "sum err at %d is %f", i, sum_err[i]);

    //         if (sum_err[i] < min_value)
    //         {
    //             min_value = sum_err[i];
    //             idx = i;
    //         }
    //     }
    //     // RCLCPP_INFO(this->get_logger(), "min value is %0.5f", sum_err[idx]);

    //     return idx;
    // }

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

    // Optimized function to compute the shortest vector between a parabola and a line
    Vector3d shortestVectorParabolaLine(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc, const Line &line)
    {
        // Analytical approach to find the closest point
        auto distanceSquared = [&](double t) -> double
        {
            Vector3d parabolaPoint = pos + t * vel + 0.5 * t * t * acc;

            Line parabolaLine = {parabolaPoint, Vector3d(0, 0, 1)}; // Treat the parabola point as a line along Z

            Vector3d displacement = shortestDisplacementBetweenLines(parabolaLine, line);
            return displacement.squaredNorm();
        };

        // Direct minimization by solving d(distanceSquared)/dt = 0
        double t0 = 0.0;    // Initial guess
        double tol = 1e-6;  // Convergence tolerance
        double step = 1e-4; // Numerical derivative step size

        // Precompute derivative function using a fixed-point iteration approach
        auto derivative = [&](double t) -> double
        {
            return (distanceSquared(t + step) - distanceSquared(t - step)) / (2 * step);
        };

        double df = derivative(t0);
        while (std::abs(df) > tol)
        {
            double d2f = (derivative(t0 + step) - df) / step; // Second derivative approximation
            t0 -= df / d2f;
            df = derivative(t0);
        }

        // Compute the final vector
        Vector3d parabolaPoint = pos + t0 * vel + 0.5 * t0 * t0 * acc;
        Line parabolaLine = {parabolaPoint, Vector3d(0, 0, 1)};

        return shortestDisplacementBetweenLines(parabolaLine, line);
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
        RCLCPP_INFO(this->get_logger(), "update request");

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
        saved_request.dartlist = {}; // empty dartlist so it forgets any old darts
        search_request();
    }
    // this function sets the target location
    void set_target_loc()
    {
        RCLCPP_INFO(this->get_logger(), "set target loc");

        if (flip)
            target_loc = {30.0, -30.0, 70.0};
        else if (!flip)
            target_loc = {30.0, 20.0, 70.0};
    }

    bool is_new_dartlist()
    {
        // function to check if the system is sending the same request to the supercomputer
        // should prevent multiple requests for the same set of darts

        // if lengths != then return false

        //
    }

    void search_request()
    {

        auto start_time = std::chrono::high_resolution_clock::now();

        // RCLCPP_INFO(this->get_logger(), "Begin DART INFO");
        // RCLCPP_INFO(this->get_logger(), "LENGTH %d", saved_request.dartlist.length);

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        grid_t *pGrid =
            grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

        /****************** END GRID INIT *********************/

        memset(pGrid->array, 1, sizeof(pGrid->array));

        // RCLCPP_INFO(this->get_logger(), "GRID SET");

        /****************** BEGIN GET DART INFO *********************/
        for (int i = 0; i < saved_request.dartlist.length; i++)
        {
            Eigen::Vector4d shift_pos = T * Eigen::Vector4d(
                                                saved_request.dartlist.dart[i].pos.x, saved_request.dartlist.dart[i].pos.y, saved_request.dartlist.dart[i].pos.z, 1);
            // RCLCPP_INFO(this->get_logger(), "shift_pos SET");

            Eigen::Vector3d shift_vel = rot * Eigen::Vector3d(
                                                  saved_request.dartlist.dart[i].vel.x, saved_request.dartlist.dart[i].vel.y, saved_request.dartlist.dart[i].vel.z);
            shift_vel.normalize();

            Eigen::Vector3d shift_acc = rot * Eigen::Vector3d(
                                                  saved_request.dartlist.dart[i].acc.x, saved_request.dartlist.dart[i].acc.y, saved_request.dartlist.dart[i].acc.z);
            shift_acc.normalize();

            // RCLCPP_INFO(this->get_logger(), "shift_vel SET");

            // Pass a pointer to the starting slot of this dart’s rays in ray_values
            // Multiply by 100 because we want voxels in terms of cm, and the position of the darts in the dartlist is in m
            ray_points(
                {shift_acc(0), shift_acc(1), shift_acc(2)},
                {shift_vel(0), shift_vel(1), shift_vel(2)},
                {shift_pos(0) * 100, shift_pos(1) * 100, shift_pos(2) * 100},
                &ray_values[i * RAY_LEN]);
            // RCLCPP_INFO(this->get_logger(), "ray points");

            for (int j = 0; j < RAY_LEN; j++)
            {
                vector_t val = ray_values[i * RAY_LEN + j];
                // Skip if the voxel is outside bounds
                if (val.x < -SIZE_X / 2 || val.x > SIZE_X / 2 || val.y < -SIZE_Y / 2 || val.y > SIZE_Y / 2 || val.z < 0 || val.z > SIZE_Z)
                    continue;
                pGrid->array[to1D(val)] = 0;
            }
        }
        auto end_dart_time = std::chrono::high_resolution_clock::now();
        auto dart_duration = std::chrono::duration_cast<std::chrono::microseconds>(end_dart_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "Dart Time taken: %lld microseconds", dart_duration.count());
        // RCLCPP_INFO(this->get_logger(), "DART INFO");

        /****************** END GET DART INFO *********************/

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

        if ((!is_previous_request(prev_start, requestMsg.start, prev_q, requestMsg.q)) && (!sent_req_flag))
        {
            RCLCPP_INFO(this->get_logger(), "start: %0.3f, %0.3f, %0.3f", requestMsg.start.x, requestMsg.start.y, requestMsg.start.z);

            RCLCPP_INFO(this->get_logger(), "Previous request: x=%0.3f, y=%0.3f, z=%0.3f", prev_start.x, prev_start.y, prev_start.z);

            // Go through each dart and if one is hitting the end effector, find the minimum shift needed to be applied to the end effector
            for (int i = 0; i < saved_request.dartlist.length; i++)
            {
                if (saved_request.dartlist.dart[i].effector)
                {
                    Line temp;
                    // convert to m to match darts
                    temp.point << saved_request.start.position.x / 100, saved_request.start.position.y / 100, saved_request.start.position.z / 100;
                    temp.point.normalize();
                    // RCLCPP_INFO(this->get_logger(), "Old target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

                    temp.direction = q2R(saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w).block(0, 2, 3, 1);
                    // RCLCPP_INFO(this->get_logger(), "EE dir: %0.3f, %0.3f, %0.3f", temp.direction(0), temp.direction(1), temp.direction(2));
                    Eigen::Vector3d dart;
                    dart << saved_request.dartlist.dart[i].vel.x, saved_request.dartlist.dart[i].vel.y, saved_request.dartlist.dart[i].vel.z;
                    dart.normalize();

                    requestMsg.target = vec_add(calculateMinShift(temp, saved_request.dartlist), requestMsg.target);
                    // RCLCPP_INFO(this->get_logger(), "New target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);
                    break;
                }
            }
            // round target to nearest whole number
            requestMsg.target.x = round(requestMsg.target.x);
            requestMsg.target.y = round(requestMsg.target.y);
            requestMsg.target.z = round(requestMsg.target.z);

            RCLCPP_INFO(this->get_logger(), "target position: %0.3f, %0.3f, %0.3f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);

            // requestMsg.elbow_shift = calculateElbowID(requestMsg.start);
            requestMsg.elbow_shift = round((2 * (requestMsg.q[0] + 3 * M_PI_4) / (3 * M_PI)) * ELBOW_POSITIONS);

            // RCLCPP_INFO(this->get_logger(), "Request Joint 0: %0.3f", requestMsg.q[0]);

            // RCLCPP_INFO(this->get_logger(), "estimated elbow: %d", requestMsg.elbow_shift);

            requestMsg.orientation = {saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w}; // 0.92, -0.38, 1.32E-12, 3.12E-12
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
                    // RCLCPP_INFO(this->get_logger(), "response : %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", vec.q[0], vec.q[1], vec.q[2], vec.q[3], vec.q[4], vec.q[5], vec.q[6]);

                    // // RCLCPP_INFO(this->get_logger(), "assigned path to vector");
                    response.path.push_back(vec);
                }
            }

            // long long responce_time = UTCTimeMS();

            // RCLCPP_INFO(this->get_logger(), "response");

            // // printf("Got to just before the loop.\n");

            // // printf("Got to after the loop.\n");

            // SEND PATH TO CONTROLLER
            publisher_->publish(response);
            sent_req_flag = false;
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
    quaternion_t q;
    vector_t ray_values[RAY_LEN * 5]; // Assuming 5 darts
    vector_t prev_start = {-1, -1, -1};
    double prev_q[7] = {0, 0, 0, 0, 0, 0, 0};
    vector_t target_loc;
    vector_t start_pos;
    Eigen::Matrix4d T;
    Eigen::Matrix3d rot;
    bool sent_req_flag = false;
    bool flip = false; // boolean to decide if target should be left or right
    matrix_msgs::msg::Searchreq saved_request;
    sensor_msgs::msg::JointState joints;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}