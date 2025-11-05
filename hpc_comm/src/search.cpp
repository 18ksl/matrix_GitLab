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
    #include "pathgen.h"
    #include "collision.h"
#include "libcomm/structs/grid.h"
#include "libcomm/defs/definitions.h"
#include "libcomm/comms/msgs.h"
#include "libcomm/util/analytic_ikin.h"  // C++ header, must be outside extern "C"

}
#define ulong_bits 64
#define ulong_mask &63
#define ulong_shift >>6
#define lgsize 1
#define VERTEX_LOCAL(v) ((v) >> (lgsize))
// Macro to set a bit to 1 in an array at the position corresponding to the local vertex index
#define SET_BIT(arr, v) do {arr[VERTEX_LOCAL((v)) ulong_shift] |= (1UL << (VERTEX_LOCAL((v)) ulong_mask));} while (0)
// Macro to test if a bit is set to 1 in an array at the position corresponding to the local vertex index
#define TEST_BIT(arr, v) ((arr[VERTEX_LOCAL((v)) ulong_shift] & (1UL << (VERTEX_LOCAL((v)) ulong_mask))) != 0)

// #include "closest_elbow.hpp"   // reusable helper

// if the port is not defined in definitions.h
#ifndef PORT
#define PORT 8085
#endif

// #ifndef ELBOW_POSITIONS
// #define ELBOW_POSITIONS 16U
// #endif

// #define ENABLE_ELBOW_TIMER 1 // Set to enable automatic elbow position testing timer

using namespace std::chrono_literals;
using namespace Eigen;
class SearchNode : public rclcpp::Node
{
public:
    SearchNode()
        : Node("search_node")
    {
        // double q_now[7] = {0.0, -0.785, 0.0, -1.571, 0.0, 1.571, 0.785};
        // vector_t ee_pos_cm = {30, 0, 59};
        // quaternion_t ee_quat = {0.92396, -0.3825, 0, 0};
        // int elbow = find_closest_elbow(q_now, ee_pos_cm, ee_quat); 
        // RCLCPP_INFO(this->get_logger(), "elbow: %d", elbow);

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

#ifndef ENABLE_ELBOW_TIMER
        subscription_ = this->create_subscription<matrix_msgs::msg::Searchreq>(
            "Search_Request", 1, std::bind(&SearchNode::update_request, this, std::placeholders::_1));
#endif
        
#ifdef ENABLE_ELBOW_TIMER
        counter = 0;            // Start at the first elbow configuration
        dir = 1;          // 1 -> ascending, -1 -> descending
        search_timer_ = this->create_wall_timer(
            10s, std::bind(&SearchNode::search_request, this));
#endif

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

        while (!tf_buffer_->canTransform("panda_link0", "panda_link8", tf2::TimePointZero, 0ms) && rclcpp::ok())
        {
        }

        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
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

        // initialize ickin and fs_nbt
        ickin.ikin.J1 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J2 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J3 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J4 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J5 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J6 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        ickin.ikin.J7 = (double*)malloc(ELBOW_POSITIONS * sizeof(double));

        ickin.ckin.P2 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P3 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P4 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        ickin.ckin.P5 = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));

        fs_nbt.NT = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.NS = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.T  = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.BS = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));
        fs_nbt.BT = (vector_t*)malloc(ELBOW_POSITIONS * sizeof(vector_t));

        u_vals   = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals   = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals0  = (double*)malloc(ELBOW_POSITIONS * sizeof(double));
        v_vals1  = (double*)malloc(ELBOW_POSITIONS * sizeof(double));



    }

    ~SearchNode() {
        FREE(ickin.ikin.J1);
        FREE(ickin.ikin.J2);
        FREE(ickin.ikin.J3);
        FREE(ickin.ikin.J4);
        FREE(ickin.ikin.J5);
        FREE(ickin.ikin.J6);
        FREE(ickin.ikin.J7);
        FREE(ickin.ckin.P2);
        FREE(ickin.ckin.P3);
        FREE(ickin.ckin.P4);
        FREE(ickin.ckin.P5);
        FREE(fs_nbt.NT);
        FREE(fs_nbt.NS);
        FREE(fs_nbt.T);
        FREE(fs_nbt.BS);
        FREE(fs_nbt.BT);
        FREE(u_vals);
        FREE(v_vals);
        FREE(v_vals0);
        FREE(v_vals1);
    }

private:
// void pg_validate_all(struct pathgen *pPG, uint32_t idx) {
    
//     const int lg_elbows = 3;
//     const int n_elbows = 8;
//     const int variation = idx & (n_elbows - 1); 
//     const uint32_t base_idx = idx >> lg_elbows;
//     uint32_t adj_idx;
//     RCLCPP_INFO(this->get_logger(), "pPG->g_max: %d %d %d", pPG->g_max.x, pPG->g_max.y, pPG->g_max.z);
//     const vector_t loc = grid_index_to_robot_position(base_idx, pPG->g_max);
//     RCLCPP_INFO(this->get_logger(), "loc: %f %f %f", loc.x, loc.y, loc.z);

//     //befor ikin, print all bits of adj_idx
//     for (int i=0;i<n_elbows;i++){
//         adj_idx = (base_idx << lg_elbows ) | i;
//         RCLCPP_INFO(this->get_logger(), "pg_validate_all: before validate: %u check: %d inv: %d", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
//     }
    

//     get_ikin(loc, pPG->orientation, &pPG->ickin, &pPG->fs_nbt, 
//                                      pPG->u_vals, pPG->v_vals, pPG->v_vals0, pPG->v_vals1, 
//                                      variation, 8);

//     for (int i = 0; i < n_elbows; i++) {
//         adj_idx = (base_idx<< lg_elbows ) | i;
//         SET_BIT((pPG->checked), adj_idx);
// 	    RCLCPP_INFO(this->get_logger(), "Setting checked %u check: %d inv: %d", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
//         if (isnan(pPG->ickin.ikin.J1[i])) {
//             RCLCPP_INFO(this->get_logger(), "pg_validate_all: ikin soln has NaN %u (%f %f %f %d)", idx, loc.x, loc.y, loc.z, i);
//             SET_BIT((pPG->invalids), adj_idx);
// 	        RCLCPP_INFO(this->get_logger(), "Setting invalids %u check: %d inv: %d", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
// //            continue;
//         }

        

//         pPG->pPose->gimbals[0] = (vector_t){0, 0, 33.3};
//         pPG->pPose->gimbals[1] = pPG->ickin.ckin.P2[i];
//         pPG->pPose->gimbals[2] = pPG->ickin.ckin.P4[i];
//         pPG->pPose->gimbals[3] = pPG->ickin.ckin.P5[i];
//         pPG->pPose->gimbals[4] = pPG->ickin.ckin.P6;
//         pPG->pPose->gimbals[5] = pPG->ickin.ckin.P7;

//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[0]: %f %f %f", pPG->pPose->gimbals[0].x, pPG->pPose->gimbals[0].y, pPG->pPose->gimbals[0].z);
//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[1]: %f %f %f", pPG->pPose->gimbals[1].x, pPG->pPose->gimbals[1].y, pPG->pPose->gimbals[1].z);
//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[2]: %f %f %f", pPG->pPose->gimbals[2].x, pPG->pPose->gimbals[2].y, pPG->pPose->gimbals[2].z);
//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[3]: %f %f %f", pPG->pPose->gimbals[3].x, pPG->pPose->gimbals[3].y, pPG->pPose->gimbals[3].z);
//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[4]: %f %f %f", pPG->pPose->gimbals[4].x, pPG->pPose->gimbals[4].y, pPG->pPose->gimbals[4].z);
//         RCLCPP_INFO(this->get_logger(), "pPG->pPose->gimbals[5]: %f %f %f", pPG->pPose->gimbals[5].x, pPG->pPose->gimbals[5].y, pPG->pPose->gimbals[5].z);
	    
//         int n_cols = inArm(pPG->pPose);
        
//         RCLCPP_INFO(this->get_logger(), "pg_validate_all: inArm returned %d for %u elbow %d", n_cols,adj_idx, i);
        
        
//         if (n_cols!=0) {
            
//             RCLCPP_INFO(this->get_logger(), "pg_validate_all: collision detected %u (%f %f %f %d) in spline %d", adj_idx, loc.x, loc.y, loc.z, i, pPG->pPose->collision_location);
            
//             SET_BIT((pPG->invalids), adj_idx);
           
//             RCLCPP_INFO(this->get_logger(), "pg_validate_all: SET_BIT invalids for adj_idx %u (elbow %d) due to collision check: %d inv: %d", adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));
            

//         } else if (n_cols==0){

//             RCLCPP_INFO(this->get_logger(), "pg_validate_all: no collision for %u elbow %d check: %d inv %d",adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));
// 	        //RESET_BIT(pPG->invalids,adj_idx);
// 	       // printf("pg_validate_all %d: RESETTING %u elbow %d check: %d inv %d\n",proc_id,adj_idx, i,TEST_BIT(pPG->checked,adj_idx),TEST_BIT(pPG->invalids,adj_idx));

//         }else{
// 		RCLCPP_INFO(this->get_logger(), "Unknown branch ERROR");
	
// 	}

	    
//         //after ikin, print all bits of adj_idx
//         //for (int i=0;i<n_elbows;i++){
//         //    adj_idx = ((base_idx<<lg_elbows ) ) | i;
//         //    printf("pg_validate_all: during validate: %u check: %d inv: %d\n", adj_idx, TEST_BIT(pPG->checked,adj_idx), TEST_BIT(pPG->invalids,adj_idx));
//         //}
    


//     }

// }
// size_t grid_pack_array(const matrix_msgs::msg::Searchreq &msg, uint32_t **outBuffer){
//     size_t packed_size = ((size_t)msg.len+31)/32;
//     *outBuffer = (uint32_t*)calloc(packed_size, sizeof(uint32_t));
//     // memset(*outBuffer, 0, packed_size*sizeof(uint32_t));

//     for(size_t i = 0; i < (size_t)msg.len; i++){
//         (*outBuffer)[i/32] |= (uint32_t)((msg.array[i] > 0) << (i % 32));
//     }
//     return packed_size;
// }

    void ray_points(vector_t ray_ort, vector_t ray_og, quaternion_t ray_quat, grid_t *pGrid)
    {
        #ifdef LOG_BLASTER
        //prepare writing to file
        FILE *f = fopen("/home/mithril/franka_ros2_ws/src/hpc_comm/src/blaster_voxels.txt", "w");
        if (!f) {
            perror("Failed to open file");
            return;
        }
        #endif
        
        // vector_t spherical = to_spherical(ray_ort);
        matrix_t basis_quat=get_rotation_matrix(ray_quat);
        vector_t q_x=basis_quat.x_prime;
        vector_t q_y=basis_quat.y_prime;
        vector_t q_z=basis_quat.z_prime;

        //make cylinder
        //apply dot product to the quaternion basis to create a cylinder along the ray_ort vector
        // using the equation of a cylinder <r cost, r sint, h>
        // but we apply it along the quaternion y axis
        double h_step = 1.0/(std::max(fabs(q_y.x),std::max(fabs(q_y.y),fabs(q_y.z))));
        for (int h = 0; h < BLASTER_LENGTH; h+=h_step*2)
        {
            for(int r=0;r<BLASTER_RADIUS;r+=2){
                for(int i=0;i<BLASTER_PI_SEGMENTS;i++){
                    double t=(2*M_PI*i/BLASTER_PI_SEGMENTS)+(((r%2)*M_PI)/2);
                    
                    // int idx=h*(BLASTER_RADIUS*pi_segments)+(r*pi_segments+i);
                    vector_t val;
                    val.x=(q_x.x*r*cos(t))+(q_z.x*r*sin(t))+(q_y.x*h) + ray_og.x;
                    val.y=(q_x.y*r*cos(t))+(q_z.y*r*sin(t))+(q_y.y*h) + ray_og.y;
                    val.z=(q_x.z*r*cos(t))+(q_z.z*r*sin(t))+(q_y.z*h) + ray_og.z;
                    if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2)-1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2)-1 || val.z < 0 || val.z > SIZE_Z-1) continue;
                    vector_t val_rounded = to_nearest_voxel(val);
                    #ifdef LOG_BLASTER
                    fprintf(f, "%0.1f %0.1f %0.1f\n", val_rounded.x, val_rounded.y, val_rounded.z);
                    #endif
                    pGrid->array[grid_robot_position_to_index(val_rounded,pGrid->max)] = 0;
                    
                }
            }
        }
        #ifdef LOG_BLASTER
        fclose(f);
        #endif
        return;
    }

static inline int find_closest_elbow(const double q_now[7],
                                   vector_t ee_pos_cm,
                                   quaternion_t ee_quat,
                                   ickin_t* ickin,
                                   fs_nbt_t* fs_nbt,
                                   double* u_vals,
                                   double* v_vals,
                                   double* v_vals0,
                                   double* v_vals1)
{
    double best_err = 1e9;
    int best_idx = 0;

    for (unsigned int v = 0; v < ELBOW_POSITIONS; ++v) {
        if (get_ikin(ee_pos_cm, ee_quat,
                    ickin, fs_nbt,
                    u_vals, v_vals, v_vals0, v_vals1,
                    v, ELBOW_POSITIONS)) {
            continue;
        }

        if (std::isnan(ickin->ikin.J1[v])) {
            continue;
        }

        double err = 0.0;
        err += std::fabs(q_now[0] - ickin->ikin.J1[v]);
        err += std::fabs(q_now[1] - ickin->ikin.J2[v]);
        err += std::fabs(q_now[2] - ickin->ikin.J3[v]);
        err += std::fabs(q_now[3] - ickin->ikin.J4[v]);
        err += std::fabs(q_now[4] - ickin->ikin.J5[v]);
        err += std::fabs(q_now[5] - ickin->ikin.J6[v]);
        err += std::fabs(q_now[6] - ickin->ikin.J7[v]);

        if (err < best_err) {
            best_err = err;
            best_idx = static_cast<int>(v);
        }
    }

    return best_idx;
} 


    // function that rounds a vector
    vector_t to_nearest_voxel(vector_t point)
    {
        return (vector_t){round(point.x), round(point.y), round(point.z)};
    }
    // function that creates a cylinder of points around the ray_ort vector
    // function that creates a cylinder of points around the ray_ort vector
    
    void ray_points_shell(vector_t ray_ort, vector_t ray_og, quaternion_t ray_quat, grid_t *pGrid)
    {
        // vector_t spherical = to_spherical(ray_ort);
        matrix_t basis_quat=get_rotation_matrix(ray_quat);
        vector_t q_x=basis_quat.x_prime;
        vector_t q_y=basis_quat.y_prime;
        vector_t q_z=basis_quat.z_prime;

        const int r=10;//cm
        //make cylinder
        //apply dot product to the quaternion basis to create a cylinder along the ray_ort vector
        // using the equation of a cylinder <r cost, r sint, h>
        // but we apply it along the quaternion y axis
        for (int h = 0; h < 35; h++) //heigh set to 35 cm
        {

            for(int i=0;i<BLASTER_PI_SEGMENTS;i++){
                double t=2*M_PI*i/BLASTER_PI_SEGMENTS;
                // int idx=i+(pi_segments*h);
                vector_t val;
                val.x=(q_x.x*r*cos(t))+(q_z.x*r*sin(t))+(q_y.x*h) + ray_og.x;
                val.y=(q_x.y*r*cos(t))+(q_z.y*r*sin(t))+(q_y.y*h) + ray_og.y;
                val.z=(q_x.z*r*cos(t))+(q_z.z*r*sin(t))+(q_y.z*h) + ray_og.z;
                                    if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2)-1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2)-1 || val.z < 0 || val.z > SIZE_Z-1) continue;

                vector_t val_rounded = to_nearest_voxel(val);
                pGrid->array[grid_robot_position_to_index(val_rounded,pGrid->max)] = 0;
                
                
            }
            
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

        // printf("Connected to server at %lld\n", time_connect);

        /************* END Network Init *****************/

        /****************** BEGIN GRID INIT *********************/

        // Allocate memory for client side grid (test grid)
        pGrid = grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));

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
        ray_quat = (quaternion_t){t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w};
    }
    // function that shifts the end effector target location when it is in collision
    // vector_t shiftEE(vector_t &EE, vector_t &dir, bool backwards)
    // {
    //     Eigen::Vector3d EE_temp(EE.x, EE.y, EE.z);
    //     EE_temp.normalize();
    //     Eigen::Vector3d dir_temp(dir.x, dir.y, dir.z);
    //     dir_temp.normalize();

    //     Vector3d minShift = EE_temp.cross(dir_temp);

    //     minShift.normalize();
    //     const int shift = 10;

    //     if (backwards)
    //     {
    //         return vec_sub(EE, (vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});
    //     }
    //     else
    //     {
    //         return vec_add(EE, (vector_t){shift * minShift(0), shift * minShift(1), shift * minShift(2)});
    //     }
    // }

    void search_request()
    {
#ifdef ENABLE_ELBOW_TIMER
        RCLCPP_INFO(this->get_logger(), "Testing elbow position %d", counter);
#endif
        auto start_time = std::chrono::high_resolution_clock::now();

        

        /****************** BEGIN GRID INIT *********************/
        // Allocate memory for client side grid (test grid)
        // grid_t *pGrid =
        //     grid_new(((cartesian_t){SIZE_X, SIZE_Y, SIZE_Z}));
        //reset pGrid to 1s
        //time the memset
        auto start_time_memset = std::chrono::high_resolution_clock::now();
        memset((pGrid)->array, 1, (pGrid)->len * sizeof(uint32_t));
        auto end_time_memset = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to memset", std::chrono::duration_cast<std::chrono::milliseconds>(end_time_memset - start_time_memset).count());

        /****************** END GRID INIT *********************/

        /****************** BEGIN GET BLASTER INFO *********************/

        //prepare writing to file
        // FILE *f = fopen("/home/mithril/franka_ros2_ws/src/hpc_comm/src/blaster_voxels.txt", "w");
        // if (!f) {
        //     perror("Failed to open file");
        //     return;
        // }
        // vector_t ray_values[RAY_LEN]; // 3 metres
        //add in constant points for base of robot
        //assume base has radius of 10cm, and height of 35cm
        //assume a shell is enough

        // auto start_time_ray_points = std::chrono::high_resolution_clock::now();
        ray_points_shell((vector_t){0,0,1},(vector_t){0,0,0},(quaternion_t){0,0,0,1}, pGrid);

        ray_points(ray_orientation, ray_origin, ray_quat, pGrid);
        // auto end_time_ray_points = std::chrono::high_resolution_clock::now();
        // RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to ray points", std::chrono::duration_cast<std::chrono::milliseconds>(end_time_ray_points - start_time_ray_points).count());




        // for (int i = 0; i < RAY_LEN; i++)
        // {
        //     vector_t val = to_nearest_voxel(ray_values[i]);
        //     if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2)-1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2)-1 || val.z < 0 || val.z > SIZE_Z-1)
        //         continue;
        //     {
        //         // RCLCPP_INFO(this->get_logger(), "elem %d before shift: %0.1f %0.1f %0.1f after shift: %0.1f %0.1f %0.1f | %0.1f %0.1f %0.1f", counter, val.x, val.y, val.z, temp.x,temp.y,temp.z,to3D(to1D(val)).x, to3D(to1D(val)).y, to3D(to1D(val)).z);
        //         // RCLCPP_INFO(this->get_logger(), "vector %0.1f %0.1f %0.1f ",val.x,val.y,val.z);
        //             fprintf(f, "%0.1f %0.1f %0.1f\n", val.x, val.y, val.z);

        //         pGrid->array[grid_robot_position_to_index(val,pGrid->max)] = 0;
        //         // RCLCPP_INFO(this->get_logger(), "array elem %d %0.1f %0.1f %0.1f", to1D(ray_values[i]), to3D(to1D(val)).x, to3D(to1D(val)).y, to3D(to1D(val)).z);

                
        //     }
        // }
        // RCLCPP_INFO(this->get_logger(), "counter: %d", counter);

        // RCLCPP_INFO(this->get_logger(), "blaster after");

        /****************** END GET BLASTER INFO *********************/
        //add constant box around end effector
        // for (int i = -17-5; i < -17+5; i++){
        //     for(int j = -5; j < 5; j++){
        //         for(int k = 60-5; k < 60+5; k++){
        //             RCLCPP_INFO(this->get_logger(), "setting %d %d %d to 0", i,j,k);
        //             pGrid->array[grid_robot_position_to_index((vector_t){i,j,k},pGrid->max)] = 0;
        //         }
        //     }
        // }
        // Send a request
        msg_request_t requestMsg;
        requestMsg.header.msgtype = eMSGREQUEST;
        // update start position for elbow
#ifdef ENABLE_ELBOW_TIMER
        geometry_msgs::msg::TransformStamped t;
                try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
        }
        saved_request.start.position.x = t.transform.translation.x * 100; // to convert to cm
        saved_request.start.position.y = t.transform.translation.y * 100; // to convert to cm
        saved_request.start.position.z = t.transform.translation.z * 100; // to convert to cm

        requestMsg.target = (vector_t){30,0,60};  // Fixed target position
        requestMsg.start = (vector_t){30,0,60};  // Fixed start position
        // requestMsg.target = (vector_t){-6.1273,-45.045,40.107};  // Fixed target position
        // requestMsg.start = (vector_t){-6.1273,-45.045,40.107};  // Fixed start position
#else
        auto start_time_transform = std::chrono::high_resolution_clock::now();
        geometry_msgs::msg::TransformStamped t;
                try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
        }
        auto end_time_transform = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to transform", std::chrono::duration_cast<std::chrono::milliseconds>(end_time_transform - start_time_transform).count());
        saved_request.start.position.x = t.transform.translation.x * 100; // to convert to cm
        saved_request.start.position.y = t.transform.translation.y * 100; // to convert to cm
        saved_request.start.position.z = t.transform.translation.z * 100; // to convert to cm
        requestMsg.start = (vector_t){round(saved_request.start.position.x), round(saved_request.start.position.y), round(saved_request.start.position.z)};
        requestMsg.target = (vector_t){round(saved_request.target.position.x), round(saved_request.target.position.y), round(saved_request.target.position.z)};
        RCLCPP_INFO(this->get_logger(), "start: %0.5f %0.5f %0.5f", requestMsg.start.x, requestMsg.start.y, requestMsg.start.z);
        RCLCPP_INFO(this->get_logger(), "quat: %0.5f %0.5f %0.5f %0.5f", saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w);
        RCLCPP_INFO(this->get_logger(), "target: %0.5f %0.5f %0.5f", requestMsg.target.x, requestMsg.target.y, requestMsg.target.z);
#endif
        
        // double q_now[7];
        // std::copy(joints.position.begin(), joints.position.begin()+7, q_now);

        /* EE pose comes from TF you already look up */
        vector_t      ee_pos_cm = { saved_request.start.position.x, saved_request.start.position.y, saved_request.start.position.z };   // analytic_ikin expects cm
        quaternion_t  ee_quat   = { saved_request.start.orientation.x, saved_request.start.orientation.y, saved_request.start.orientation.z, saved_request.start.orientation.w };
        // quaternion_t  ee_quat   = { -0.48456,0.81054,0.30369,-0.12647 };
#ifndef ENABLE_ELBOW_TIMER
        // double q_now[7];
        // std::copy(joints.position.begin(), joints.position.begin()+7, q_now);
        //time the find_closest_elbow
        auto start_time_find_closest_elbow = std::chrono::high_resolution_clock::now();
        int elbow = find_closest_elbow(joints.position.data(), ee_pos_cm, ee_quat, 
                                 &ickin, &fs_nbt, 
                                 u_vals, v_vals, v_vals0, v_vals1);
        auto end_time_find_closest_elbow = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to find closest elbow", std::chrono::duration_cast<std::chrono::milliseconds>(end_time_find_closest_elbow - start_time_find_closest_elbow).count());
        RCLCPP_INFO(this->get_logger(), "Closest elbow variation = %d", elbow);
#endif
        // memcpy(requestMsg.q, joints.position.data(), 7 * sizeof(double));
        // requestMsg.q[0] = std::max(-3 * M_PI_4, std::min(requestMsg.q[0], 3 * M_PI_4));

#ifdef ENABLE_ELBOW_TIMER
        requestMsg.elbow_shift = counter;
#else
        requestMsg.elbow_shift = elbow;  // Default to position 7 when timer is disabled
#endif
        
        #ifdef ENABLE_ELBOW_TIMER
        requestMsg.orientation = (quaternion_t){0.92,0.38,0.0,0.0};//(quaternion_t){0.92,0.38,0.0,0.0};
        requestMsg.hitting_end_effector = 0;
        #else
        requestMsg.hitting_end_effector = saved_request.effector;
        if(requestMsg.hitting_end_effector){
            RCLCPP_INFO(this->get_logger(), "Hitting end effector");
        }
        requestMsg.orientation = (quaternion_t){t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w};
        #endif
        // compress the grid
        auto start_time_grid_pack = std::chrono::high_resolution_clock::now();
        // size_t packed_size = grid_pack_array(saved_request, &requestMsg.packed_grid);
        size_t packed_size = grid_pack(pGrid, &requestMsg.packed_grid);
        // RCLCPP_INFO(this->get_logger(), "saved_request.len: %d", saved_request.len);
        //grid_pack(ray_orientation, ray_origin, ray_quat, pGrid, &requestMsg.packed_grid);
        size_t msg_size = MSG_SIZE(msg_request_t) + packed_size * sizeof(uint32_t);
        auto end_time_grid_pack = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to pack grid", std::chrono::duration_cast<std::chrono::milliseconds>(end_time_grid_pack - start_time_grid_pack).count());
        msg_response_t *pResp = (msg_response_t *)malloc(sizeof(msg_response_t));
        auto send_start_time = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld microseconds to send request", std::chrono::duration_cast<std::chrono::microseconds>(send_start_time - start_time).count());
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to send request", std::chrono::duration_cast<std::chrono::milliseconds>(send_start_time - start_time).count());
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
        auto send_end_time = std::chrono::high_resolution_clock::now();
        RCLCPP_INFO(this->get_logger(), "Took %lld microseconds to receive response", std::chrono::duration_cast<std::chrono::microseconds>(send_end_time - send_start_time).count());
        RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to receive response", std::chrono::duration_cast<std::chrono::milliseconds>(send_end_time - send_start_time).count());
        //print off current time
        auto now = this->now();
        auto current_time_ms = now.nanoseconds() / 1000000;
        RCLCPP_INFO(this->get_logger(), "Current time: %lld", current_time_ms);
        // Allocate and receive the path
        pResp->path = (rpose_t *)malloc(pResp->n_path * sizeof(rpose_t));
        ssize_t receive = recv(soc, pResp->path, pResp->n_path * sizeof(rpose_t), MSG_WAITALL);
        matrix_msgs::msg::Vector7 vec = matrix_msgs::msg::Vector7();
        matrix_msgs::msg::Searchresp response = matrix_msgs::msg::Searchresp();
        matrix_msgs::msg::Vector7 intermediate_vec; // Copy the current vector
        bool intermediate_added = false;
        if ((receive != -1) && (receive != 0))
        {
            // Check between current position and first waypoint
            if (((joints.position[0] > 0 && pResp->path[0].joints[0] < 0) || 
                 (joints.position[0] < 0 && pResp->path[0].joints[0] > 0)) &&
                (joints.position[1] > 0)) {
                    RCLCPP_INFO(this->get_logger(), "Adding intermediate waypoint between current and first waypoint");
                for (int j = 0; j < 7; j++)
                {
                    intermediate_vec.q[j] = pResp->path[0].joints[j];
                }
                intermediate_vec.q[1] = -0.785; // Set joint 2 to -0.785
                RCLCPP_INFO(this->get_logger(), "intermediate_vec: %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", intermediate_vec.q[0], intermediate_vec.q[1], intermediate_vec.q[2], intermediate_vec.q[3], intermediate_vec.q[4], intermediate_vec.q[5], intermediate_vec.q[6]);
                response.path.push_back(intermediate_vec);
            }

            // Process all waypoints and check for elbow folding between consecutive waypoints
            for (int i = 0; i < pResp->n_path; i++)
            {
                for (int j = 0; j < 7; j++)
                {
                    vec.q[j] = pResp->path[i].joints[j];
                }
                response.path.push_back(vec);
                RCLCPP_INFO(this->get_logger(), "Path %d %0.5f %0.5f %0.5f",i,pResp->path[i].position.x,pResp->path[i].position.y,pResp->path[i].position.z);
                
                // Check if we need an intermediate waypoint between current and next waypoint
                if (i < pResp->n_path - 1) {
                    if (((pResp->path[i].joints[0] > 0 && pResp->path[i+1].joints[0] < 0) || 
                         (pResp->path[i].joints[0] < 0 && pResp->path[i+1].joints[0] > 0)) &&
                        (pResp->path[i].joints[1] > 0)) {
                        RCLCPP_INFO(this->get_logger(), "Adding intermediate waypoint between waypoints %d and %d", i, i+1);
                        for (int j = 0; j < 7; j++)
                        {
                            intermediate_vec.q[j] = pResp->path[i+1].joints[j];
                        }
                        intermediate_vec.q[1] = -0.5; // Set joint 2 to -0.785
                        RCLCPP_INFO(this->get_logger(), "intermediate_vec: %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", intermediate_vec.q[0], intermediate_vec.q[1], intermediate_vec.q[2], intermediate_vec.q[3], intermediate_vec.q[4], intermediate_vec.q[5], intermediate_vec.q[6]);
                        response.path.push_back(intermediate_vec);
                    }
                }
            }
        }
        for (const auto& vec : response.path) {
            RCLCPP_INFO(this->get_logger(), "Response vector: %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f %0.5f", 
                        vec.q[0], vec.q[1], vec.q[2], vec.q[3], vec.q[4], vec.q[5], vec.q[6]);
        }
        publisher_->publish(response);
        RCLCPP_INFO(this->get_logger(),"--------------------------------");
        auto send_duration = std::chrono::duration_cast<std::chrono::microseconds>(send_end_time - start_time);
        RCLCPP_INFO(this->get_logger(), "Time taken to get solution: %lld microseconds", send_duration.count());
        //Time in milliseconds
        auto send_duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(send_duration);
        RCLCPP_INFO(this->get_logger(), "Time taken to get solution: %lld milliseconds", send_duration_ms.count());
        RCLCPP_INFO(this->get_logger(),"--------------------------------");
        sent_req_flag = false;

        FREE(pResp->path);
        FREE(pResp);

        // auto end_time = std::chrono::high_resolution_clock::now();
        // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - send_end_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken to get response: %lld microseconds", duration.count());

        // duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken: %lld microseconds", duration.count());

#ifdef ENABLE_ELBOW_TIMER
        // advance counter for next iteration
        counter += dir;
        // reverse direction on the ends to create 0→7→0 sweep
        if (counter == ELBOW_POSITIONS - 1) {
            dir = -1;
        } else if (counter == 0) {
            dir = 1;
        }
        // // Skip elbow position 4
        // if (counter == ELBOW_POSITIONS/2) {
        //     counter += dir;
        // }
#endif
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

    rclcpp::Publisher<matrix_msgs::msg::Searchresp>::SharedPtr publisher_;
    rclcpp::Subscription<matrix_msgs::msg::Searchreq>::SharedPtr subscription_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
    std::chrono::time_point<std::chrono::high_resolution_clock> global_start_time;

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_stat_bcr_;
    int soc;
    rclcpp::TimerBase::SharedPtr tf2_timer_;
#ifdef ENABLE_ELBOW_TIMER
    rclcpp::TimerBase::SharedPtr search_timer_;
    int counter;           // current elbow configuration index
    int dir;         // sweep direction: +1 (0→7), -1 (7→0)
#endif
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
    quaternion_t ray_quat;
    grid_t *pGrid;
    ickin_t ickin = {0};
    fs_nbt_t fs_nbt = {0};
    double *u_vals = nullptr;
    double *v_vals = nullptr;
    double *v_vals0 = nullptr;
    double *v_vals1 = nullptr;
    unsigned int allocated_variations = 0;
};



int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SearchNode>());
    rclcpp::shutdown();
    return 0;
}