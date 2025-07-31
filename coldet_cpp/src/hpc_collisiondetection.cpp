#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cstring>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/bool.hpp"
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "hpc_comm/constants.hpp"
extern "C"
{
    // #include "libcomm/util/linalg.h"

// #include "libcomm/structs/grid.h"
// #include "libcomm/defs/coordinates.h"
// #include "libcomm/defs/definitions.h"
// unsigned int inArm(struct pose *pPose);
}
#include "libcomm/util/collision.h"
using namespace std::chrono_literals;

typedef Eigen::Matrix<double, 2, 1> Vector2f;
class HPCCollisionDetection : public rclcpp::Node
{
public:
    HPCCollisionDetection()
        : Node("hpc_collision_detection")
    {
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        tf2_timer_ = this->create_wall_timer(
            1ms, std::bind(&HPCCollisionDetection::tf2_timer_callback, this));
        // Subscribe to Pico status instead of using a timer
        pico_sub = this->create_subscription<std_msgs::msg::Bool>(
            "pico_status", 1, std::bind(&HPCCollisionDetection::pico_callback, this, std::placeholders::_1));

        // blaster_sub = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
        //     "ViconSystem", 1, std::bind(&HPCCollisionDetection::blaster_callback, this, std::placeholders::_1));

        col_pub = this->create_publisher<matrix_msgs::msg::Searchreq>("Search_Request", 1);


    }

private:
// inline void map_to_origin(struct pose *pPose)
// {
//     /*
//     * _Summary_:
//     *   We take the vector represented by each joint to be a vector pointing from the previous joint to 
//     *   the current joint. So here we take that vector and map it to the origin by subtracting the
//     *   coordinates of the previous joint from the current joint. Giving us teh spline vectors bound to
//     *   the origin.
//     * 
//     * _Args_:
//     *   joints:         vector_t pointer to the array of joint vector_ts.
//     *   num_joints:     unsigned int representing the number of joints in the robot arm
//     * 
//     * _Returns_:
//     *   axis_joints:    vector_t pointer to the array of joint vector_ts mapped to the origin.
//     */

//     if (pPose == NULL){
//         fprintf(stderr, "Map to origin pose null\n");
//         #if !defined NO_MPI
//         MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
//         #endif
//     }

//     pPose->axis_splines[0] = (vector_t){0, 0, 0};

//     for (unsigned int i = 1; i < N_GIMBALS; i++){
//         pPose->axis_splines[i-1] = (vector_t){
//             pPose->splines[i].x - pPose->splines[i - 1].x, 
//             pPose->splines[i].y - pPose->splines[i - 1].y, 
//             pPose->splines[i].z - pPose->splines[i - 1].z
//         };
//     }
//     for (int i = 0; i < N_GIMBALS-1; i++){
//         RCLCPP_INFO(this->get_logger(), "Arm spline in map_to_origin %d: %f %f %f", i, pPose->axis_splines[i].x, pPose->axis_splines[i].y, pPose->axis_splines[i].z);
//     }
//     RCLCPP_INFO(this->get_logger(), "--------------------------------");

// }

// inline void get_major_bounds(vector_t *splines, size_t n_splines, struct limits *lims)
// {
//     /*
//     * _Summary_:
//     *   This function calculates the bounds of the robot arm. The bounds are the minimum and maximum values
//     *   of x, y, and z for the arm. The bounds are calculated by taking the minimum and maximum values of
//     *   x, y, and z for the arm and subtracting the radius of the arm to the minimum value and adding the
//     *   radius from the maximum value.
//     * 
//     * _Args_:
//     *   splines:    vector_t pointer to the array of joint vector_ts mapped to the origin.
//     *   radius:     unsigned int representing the radius of the robot arm.
//     *   num_joints: unsigned int representing the number of joints in the robot arm
//     * 
//     * _Returns_:
//     *   bounds:     double pointer to the array of bounds of length 6.
//     */

//     lims->max.x = splines[0].x;   // max_x
//     lims->min.x = splines[0].x;   // min_x
//     lims->max.y = splines[0].y;   // max_y
//     lims->min.y = splines[0].y;   // min_y
//     lims->max.z = splines[0].z;   // max_z
//     lims->min.z = splines[0].z;   // min_z

//     for (unsigned int i = 0; i < n_splines; i++)
//     {
//         // Find the minimum and maximum values of x, y, and z for the arm
//         if (splines[i].x < lims->min.x) // min_x
//             lims->min.x = splines[i].x;
//         if (splines[i].x > lims->max.x) // max_x
//             lims->max.x = splines[i].x;

//         if (splines[i].y < lims->min.y) // min_y
//             lims->min.y = splines[i].y;
//         if (splines[i].y > lims->max.y) // max_y
//             lims->max.y = splines[i].y;

//         if (splines[i].z < lims->min.z) // min_z
//             lims->min.z = splines[i].z;
//         if (splines[i].z > lims->max.z) // max_z
//             lims->max.z = splines[i].z;
//     }

//     // OjO: We might want more padding for the bounds than just the radius
//     lims->min.x -= RADIUS;
//     lims->max.x += RADIUS;
//     lims->min.y -= RADIUS;
//     lims->max.y += RADIUS;
//     lims->min.z -= RADIUS;
//     lims->max.z += RADIUS;
// }

// inline void get_minor_bounds(struct pose *pPose)
// {
//     /*
//     * _Summary_:
//     *   This function calculates the bounds for the splines of the arm. The bounds are the minimum and maximum 
//     *   values of x, y, and z for the splines. The bounds are calculated by taking the minimum and maximum values 
//     *   of x, y, and z for the arm and subtracting the radius of the arm to the minimum value and adding the
//     *   radius from the maximum value.
//     * 
//     * _Args_:
//     *   splines:    vector_t pointer to the array of joint vector_ts mapped to the origin.
//     *   radius:     unsigned int representing the radius of the robot arm.
//     *   num_joints: unsigned int representing the number of joints in the robot arm
//     * 
//     * _Returns_:
//     *   bounds:     2D double array pointer of shape (number_of_joints - 1)x6.
//     */

//     // Define the 2D array to hold the bounds of the robot arm
//     // Rows are the splines and Columns are the bounds of the joints
//     struct limits *spline_bounds = pPose->minor_limits;
//     if(!spline_bounds){
//         fprintf(stderr, "Error allocating memory | Spline Bounds");
//         #if !defined NO_MPI
//         MPI_Abort(MPI_COMM_WORLD, MPI_ERR_NO_MEM);
//         #endif
//     }

//     for (unsigned int i = 1; i < N_GIMBALS; i++) {   
//         // Setup splines to check
//         vector_t current_splines[2];
//         current_splines[0] = pPose->axis_splines[i - 1];
//         current_splines[1] = pPose->axis_splines[i];
//         // Get bounds of splines
//         get_major_bounds(current_splines, 2, &spline_bounds[i-1]);
//     }

//     // for (int i = 1; i < N_GIMBALS; i++){
//     //     pPose->minor_limits[i-1].min = (vector_t){
//     //         fmin(pPose->splines[i].x, pPose->splines[i - 1].x) - RADIUS, 
//     //         fmin(pPose->splines[i].y, pPose->splines[i - 1].y) - RADIUS, 
//     //         fmin(pPose->splines[i].z, pPose->splines[i - 1].z) - RADIUS
//     //     };
//     //     pPose->minor_limits[i-1].max = (vector_t){
//     //         fmax(pPose->splines[i].x, pPose->splines[i - 1].x) + RADIUS, 
//     //         fmax(pPose->splines[i].y, pPose->splines[i - 1].y) + RADIUS, 
//     //         fmax(pPose->splines[i].z, pPose->splines[i - 1].z) + RADIUS
//     //     };
//     // }
// }

// void generate_operators(struct pose *pPose)
// {
//     /*
//     * _Summary_:
//     *   This function generates the operators for the robot arm. The operators are the matrices that
//     *   rotate the robot arm splines about the axis of the spline.
//     * 
//     * _Args_:
//     *   axis_splines:   vector_t pointer to the array of axis splines.
//     *   num_joints:     unsigned int representing the number of joints in the robot arm.
//     * 
//     * _Returns_:
//     *   operators:  3D vector_t array pointer of shape (number_of_joints)x3x3.
//     */

//     matrix_t *operators = pPose->operators;
//     vector_t * axis_splines = pPose->axis_splines;

//     for (unsigned int i = 1; i < N_GIMBALS; i++){

//         vector_t axis_vec;
//         vector_t axis_spline_norm;
//         vector_t u1, u2;

//         // Check if the spline is colinear with the x-axis
//         if (vec_colinear(axis_splines[i]))
//         {
//             axis_vec = (vector_t){0, 1, 0};
//         }
//         // else
//         // {
//         //     axis_vec = (vector_t){1, 0, 0};
//         // }

//         // Calculate the cross product of the axis spline and the axis vector
//         axis_spline_norm = vec_normalize(axis_splines[i]);

//         // u1 = vec_cross(axis_spline_norm, axis_vec);
//         u1 = (vector_t){axis_spline_norm.y, -axis_spline_norm.x, 0};
//         u1 = vec_normalize(u1);

//         u2 = vec_cross(axis_spline_norm, u1);
//         u2 = vec_normalize(u2); // DO I NEED THIS?

//         operators[i-1].x_prime = u1;
//         operators[i-1].y_prime = u2;
//         operators[i-1].z_prime = axis_spline_norm;

//     }
//     // Print the operators
//     // for (int i = 0; i < N_GIMBALS; i++) {
//     //     RCLCPP_INFO(this->get_logger(), "Operator %d:", i);
//     //     RCLCPP_INFO(this->get_logger(), "%f %f %f", operators[i].x_prime.x, operators[i].x_prime.y, operators[i].x_prime.z);
//     //     RCLCPP_INFO(this->get_logger(), "%f %f %f", operators[i].y_prime.x, operators[i].y_prime.y, operators[i].y_prime.z);
//     //     RCLCPP_INFO(this->get_logger(), "%f %f %f", operators[i].z_prime.x, operators[i].z_prime.y, operators[i].z_prime.z);
//     // }
//     // RCLCPP_INFO(this->get_logger(), "--------------------------------");
// }

// unsigned int inCylinder(vector_t spline, matrix_t operator_, vector_t point)
// {
//     /*
//     * _Summary_:
//     *   This function checks if a point is within a cylinder.
//     * 
//     * _Args_:
//     *   spline:     vector_t structure representing the spline of the robot arm.
//     *   operator_:   vector_t pointer to the columns of the operators for the current spline of the robot arm.
//     *   point:      vector_t structure representing the point to check if it is within the cylinder.
//     *   radius:     unsigned int representing the radius of the robot arm.
//     * 
//     * _Returns_:
//     *   int: unsigned int representing if the point is within the cylinder.
//     */

//     vector_t new_basis_point = mat_dot(operator_, point);
    
//     double spline_length = vec_norm(spline);
//     double cyl = (new_basis_point.x * new_basis_point.x) + (new_basis_point.y * new_basis_point.y);
//     if( (cyl <= (double)(RADIUS*RADIUS))     &&
//         (new_basis_point.z <= spline_length) &&
//         (new_basis_point.z >= 0))            {
//             RCLCPP_INFO(this->get_logger(), "Point %f %f %f is within the cylinder", point.x, point.y, point.z);
//             return 1;
//         }
//     return 0;
// }

// // Returns 1 if the point is within the major limits of the arm
// inline unsigned int checkMajors(struct limits *major_limits, vector_t point){
//     if(((point.x < major_limits->min.x) || (point.x > major_limits->max.x)) ||
//         ((point.y < major_limits->min.y) || (point.y > major_limits->max.y)) ||
//         ((point.z < major_limits->min.z) || (point.z > major_limits->max.z)))
//         return 0;
//     return 1;
// }

// unsigned int inSpline(struct pose *pPose, vector_t point){
//     /*
//     * _Summary_:
//     *   This function checks if a point is within the spline of the robot arm.
//     * 
//     * _Args_:
//     *   splines:        vector_t pointer to the array of joint vector_ts.
//     *   axis_splines:   vector_t pointer to the array of axis splines; which are the joint vector_ts mapped to the origin.
//     *   point:          vector_t structure representing the point to check if it is within the spline.
//     *   operators:      2D vector_t array pointer of shape (number_of_joints)x3x3 representing the operators for the robot arm.
//     *   major_limits:   double pointer to the array of bounds of length 6 representing the major bounds of the robot arm.
//     *   spline_limits:  2D double array pointer of shape (number_of_joints - 1)x6 representing the minor bounds of the robot arm.
//     *   radius:         unsigned int representing the radius of the robot arm.
//     *   num_joints:     unsigned int representing the number of joints in the robot arm.
//     * 
//     * _Returns_:
//     *   int: unsigned int representing if the point is within the spline.
//     */
//     for (unsigned int i = 1; i < N_GIMBALS; i++){
//         // Shift the point so that the current joint becomes the origin for the
//         // subsequent checks. This puts the point in the same reference frame
//         // as the minor limits and the cylinder operator that were all
//         // constructed in the axis-spline (local) frame.
//         vector_t shifted_point = vec_sub(point, pPose->splines[i - 1]);

//         if (inCylinder(pPose->axis_splines[i-1], pPose->operators[i-1], shifted_point)){
//             RCLCPP_INFO(this->get_logger(), "Point %f %f %f is within the cylinder", point.x, point.y, point.z);
//             return 1;
//         }


//         // First, do a cheap AABB check against the minor limits for this spline
//         if ((shifted_point.x < pPose->minor_limits[i - 1].min.x || shifted_point.x > pPose->minor_limits[i - 1].max.x)
//             || (shifted_point.y < pPose->minor_limits[i - 1].min.y || shifted_point.y > pPose->minor_limits[i - 1].max.y)
//             || (shifted_point.z < pPose->minor_limits[i - 1].min.z || shifted_point.z > pPose->minor_limits[i - 1].max.z)) {
//             continue;
//         }

//         // The point is inside the bounding box, now perform the expensive
//         // cylinder test.
//         if (inCylinder(pPose->axis_splines[i-1], pPose->operators[i-1], shifted_point))
//             return 1;
//     }
//     return 0;
// }

// unsigned int inArm(struct pose *pPose){
//     /*
//     * _Summary_:
//     *   This function checks if a point is within the spline of the robot arm.
//     * 
//     * _Args_:
//     *   splines:            vector_t pointer to the array of joint vector_ts.
//     *   random_points:      vector_t pointer to the array of random points to check if they are within the spline.
//     *   radius:             unsigned int representing the radius of the robot arm.
//     *   num_joints:         unsigned int representing the number of joints in the robot arm.
//     *   num_rand_points:    unsigned int representing the number of random points to check if they are within the spline.
//     *   num_valid_points:   unsigned int pointer to the number of valid points within the spline.
//     * 
//     * _Returns_:
//     *   points_inSpline:    vector_t pointer to the array of points that are within the spline.
//     */
	
//     if(!pPose) {
//         // #ifdef DEBUG
//         RCLCPP_INFO(this->get_logger(), "inArm: pPose is NULL\n");
//         // #endif
//         return 0;
//     }
//     if(!pPose->invalid_points || pPose->n_invalid_points == 0) {
//         // #ifdef DEBUG
//         RCLCPP_INFO(this->get_logger(), "inArm: no invalid_points or n_invalid_points=0\n");
//         // #endif
//         return 0;
//     }

//     #ifdef DEBUG
//     if(proc_id == 0) printf("inArm: checking %zu invalid points against robot arm\n", pPose->n_invalid_points);
//     if(proc_id == 0) printf("inArm: robot splines:\n");
//     if(proc_id == 0) printf("  spline[0]: %f %f %f\n", pPose->splines[0].x, pPose->splines[0].y, pPose->splines[0].z);
//     if(proc_id == 0) printf("  spline[1]: %f %f %f\n", pPose->splines[1].x, pPose->splines[1].y, pPose->splines[1].z);
//     if(proc_id == 0) printf("  spline[2]: %f %f %f\n", pPose->splines[2].x, pPose->splines[2].y, pPose->splines[2].z);
//     if(proc_id == 0) printf("  spline[3]: %f %f %f\n", pPose->splines[3].x, pPose->splines[3].y, pPose->splines[3].z);
//     if(proc_id == 0) printf("  spline[4]: %f %f %f\n", pPose->splines[4].x, pPose->splines[4].y, pPose->splines[4].z);



//     #endif
//     unsigned int num_valid_points_idx = 0;
//     // for (int i = 0; i < N_GIMBALS; i++){
//     //     RCLCPP_INFO(this->get_logger(), "Arm spline %d: %f %f %f", i, pPose->splines[i].x, pPose->splines[i].y, pPose->splines[i].z);
//     // }
//     // RCLCPP_INFO(this->get_logger(), "--------------------------------");
//     map_to_origin(pPose);
//     // for (int i = 0; i < N_GIMBALS; i++){
//     //     RCLCPP_INFO(this->get_logger(), "Arm axis_spline %d: %f %f %f", i, pPose->axis_splines[i].x, pPose->axis_splines[i].y, pPose->axis_splines[i].z);
//     // }
//     // RCLCPP_INFO(this->get_logger(), "--------------------------------");
//     generate_operators(pPose);
//     get_major_bounds(pPose->axis_splines, N_GIMBALS, &pPose->major_limits);
//     for (int i = 0; i < N_GIMBALS; i++){
//         RCLCPP_INFO(this->get_logger(), "Major bounds %d: %f %f %f %f %f %f", i, pPose->major_limits.min.x, pPose->major_limits.max.x, pPose->major_limits.min.y, pPose->major_limits.max.y, pPose->major_limits.min.z, pPose->major_limits.max.z);
//     }
//     RCLCPP_INFO(this->get_logger(), "--------------------------------");
//     get_minor_bounds(pPose);
//     for (int i = 0; i < N_GIMBALS-1; i++){
//         RCLCPP_INFO(this->get_logger(), "Minor bounds %d: %f %f %f %f %f %f", i, pPose->minor_limits[i].min.x, pPose->minor_limits[i].max.x, pPose->minor_limits[i].min.y, pPose->minor_limits[i].max.y, pPose->minor_limits[i].min.z, pPose->minor_limits[i].max.z);
//     }
//     RCLCPP_INFO(this->get_logger(), "--------------------------------");

//     #ifdef DEBUG
//     if(proc_id == 0) printf("inArm: major bounds: x[%f,%f] y[%f,%f] z[%f,%f]\n", 
//                            pPose->major_limits.min.x, pPose->major_limits.max.x,
//                            pPose->major_limits.min.y, pPose->major_limits.max.y,
//                            pPose->major_limits.min.z, pPose->major_limits.max.z);
//     #endif
//     int points_checked = 0;
//     int points_in_bounds = 0;
//     int points_in_spline = 0;
//     int check_majors = 0;

//     for (unsigned int i = 0; i < pPose->n_invalid_points; i++)
//     {
//         points_checked++;
//         // Check that the point is within major bounds
//         if(!checkMajors(&pPose->major_limits, vec_sub(pPose->invalid_points[i], pPose->splines[0]))) {
//             check_majors++;
//             continue;
//         }
//         points_in_bounds++;
        
//         // Check if the point is within a spline
//         if (inSpline(pPose, pPose->invalid_points[i])) {
//             points_in_spline++;
//             #ifdef DEBUG
//             if(proc_id == 0) printf("inArm: COLLISION DETECTED with point %f %f %f\n", 
//                                    pPose->invalid_points[i].x, pPose->invalid_points[i].y, pPose->invalid_points[i].z);
//             #endif
//             return 1;
//         }
//     }
    
    
//     RCLCPP_INFO(this->get_logger(), "inArm: checked %d points, %d in bounds, %d in spline, %d in majors, returning 0\n", 
//                            points_checked, points_in_bounds, points_in_spline, check_majors);
    
//     return 0;
// }


// size_t check_invalids(grid_t *pGrid, vector_t **invalids){
//     *invalids = (vector_t*)malloc(pGrid->len*sizeof(vector_t));
//     size_t n_invalids = 0;
//     for(int g_gbl = 0; g_gbl < pGrid->len; g_gbl++){
//         if(pGrid->array[g_gbl] <= 0)
//             (*invalids)[n_invalids++] = grid_index_to_robot_position(g_gbl, pGrid->max);
//     }
//     return n_invalids;
// }
    void ray_points(vector_t ray_og, quaternion_t ray_quat, pose_t *pPose)
    {
        
        // vector_t spherical = to_spherical(ray_ort);
        matrix_t basis_quat=get_rotation_matrix(ray_quat);
        vector_t q_x=basis_quat.x_prime;
        vector_t q_y=basis_quat.y_prime;
        vector_t q_z=basis_quat.z_prime;
        vector_t val;
        vector_t val_rounded;
        vector_t val_prev={0,0,0};
        const int pi_segments=10;
        //make cylinder
        //apply dot product to the quaternion basis to create a cylinder along the ray_ort vector
        // using the equation of a cylinder <r cost, r sint, h>
        // but we apply it along the quaternion y axis
        double h_step = 1.0/(std::max(fabs(q_y.x),std::max(fabs(q_y.y),fabs(q_y.z))));
        for (int h = 0; h < BLASTER_LENGTH; h+=h_step)
        {
            for(int r=0;r<1;r++){
                for(int i=0;i<4;i++){
                    double t=(2*M_PI*i/BLASTER_PI_SEGMENTS)+(((r%2)*M_PI)/2);
                    
                    // int idx=h*(BLASTER_RADIUS*pi_segments)+(r*pi_segments+i);

                    val.x=(q_x.x*r*cos(t))+(q_z.x*r*sin(t))+(q_y.x*h) + ray_og.x;
                    val.y=(q_x.y*r*cos(t))+(q_z.y*r*sin(t))+(q_y.y*h) + ray_og.y;
                    val.z=(q_x.z*r*cos(t))+(q_z.z*r*sin(t))+(q_y.z*h) + ray_og.z;
                    if (val.x < -SIZE_X / 2 || val.x > (SIZE_X / 2)-1 || val.y < -SIZE_Y / 2 || val.y > (SIZE_Y / 2)-1 || val.z < 0 || val.z > SIZE_Z-1) continue;
                    val_rounded = (vector_t){round(val.x), round(val.y), round(val.z)};
                    pPose->invalid_points[pPose->n_invalid_points++] = val_rounded;
                    if(val_rounded.x == val_prev.x && val_rounded.y == val_prev.y && val_rounded.z == val_prev.z){
                        continue;
                    }
                    RCLCPP_INFO(this->get_logger(), "Point %f %f %f", val_rounded.x, val_rounded.y, val_rounded.z);
                    val_prev = val_rounded;
                    
                }
            }
            
        }
        return;
    }
    // New callback for Pico status messages
    void pico_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data) {
            check_collisions();
        }
    }

    void check_collisions()
    {
        geometry_msgs::msg::TransformStamped t;

        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                RCLCPP_DEBUG(this->get_logger(), "Looking up transform from %s to %s", source_frame.c_str(), target_frame.c_str());
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_ERROR(this->get_logger(), "Transform lookup failed from %s to %s: %s", source_frame.c_str(), target_frame.c_str(), ex.what());
                return false;
            }
        };

        // Create a search request message with the desired start and target position of the end effector
        // Set up start and target positions for request
        auto set_request_positions = [&]()
        {
            request.start.position.x = t.transform.translation.x * 100;
            request.start.position.y = t.transform.translation.y * 100;
            request.start.position.z = t.transform.translation.z * 100;

            request.target.position.x = t.transform.translation.x * 100;
            request.target.position.y = t.transform.translation.y * 100;
            request.target.position.z = t.transform.translation.z * 100;

            RCLCPP_INFO(this->get_logger(), "End effector position %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);


            request.start.orientation.x = t.transform.rotation.x;
            request.start.orientation.y = t.transform.rotation.y;
            request.start.orientation.z = t.transform.rotation.z;
            request.start.orientation.w = t.transform.rotation.w;

            request.target.orientation.x = t.transform.rotation.x;
            request.target.orientation.y = t.transform.rotation.y;
            request.target.orientation.z = t.transform.rotation.z;
            request.target.orientation.w = t.transform.rotation.w;
            // // RCLCPP_INFO(this->get_logger(), "start: %0.3f %0.3f %0.3f", request.start.position.x, request.start.position.y, request.start.position.z);
        };
        // RCLCPP_INFO(this->get_logger(), "request position %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);

        // Get end effector location (panda_link8)
        if (!lookup_transform("panda_link0", "panda_link8"))
            return;

        set_request_positions();
        // Set pose struct also convert to cm
        pose_t *pPose;
        pPose = (pose_t *)malloc(sizeof(pose_t));
        pPose->invalid_points = (vector_t *)malloc(RAY_LEN*sizeof(vector_t));
        pPose->n_invalid_points = 0;
        // Base link is fixed
        pPose->splines[0] = (vector_t){0, 0, 33.3};

        // Links we want to get transforms for
        const char* links[] = {"panda_link3", "panda_link4", "panda_link5", "panda_link7", "panda_link8"};
        
        // Get transforms for each link
        for (int i = 0; i < 5; i++) {
            if (!lookup_transform("panda_link0", links[i]))
                return;
            pPose->splines[i + 1] = (vector_t){
                t.transform.translation.x * 100,
                t.transform.translation.y * 100,
                t.transform.translation.z * 100
            };
            // RCLCPP_INFO(this->get_logger(), "Link %d position %f %f %f", i + 1, pPose->splines[i + 1].x, pPose->splines[i + 1].y, pPose->splines[i + 1].z);
        }
        //assign voxels to pose struct
        ray_points(blasterPos, blasterQuat, pPose);
        RCLCPP_INFO(this->get_logger(), "Number of invalid points: %d", pPose->n_invalid_points);

        // map_to_origin(pPose);
        

        int n_cols = inArm(pPose);
        if(n_cols!=0){
            RCLCPP_INFO(this->get_logger(), "Collision detected");
        }
        RCLCPP_INFO(this->get_logger(), "--------------------------------");
        //clear grid
        free(pPose->invalid_points);
        free(pPose);

    }
    

    const Eigen::Vector4d R2q(const Eigen::Matrix3d &R)
    {
        double w, x, y, z;

        w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<double>(0)));
        x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<double>(0)));
        y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<double>(0)));
        z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<double>(0)));

        if (R(2, 1) < R(1, 2))
            x = -x;
        if (R(0, 2) < R(2, 0))
            y = -y;
        if (R(1, 0) < R(0, 1))
            z = -z;

        Eigen::Vector4d q;
        q << w, x, y, z;
        return q;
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

    void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    {
        // Get the registration transform and store in T
        double x = msg.transform.rotation.x;
        double y = msg.transform.rotation.y;
        double z = msg.transform.rotation.z;
        double w = msg.transform.rotation.w;
        Tq << x, y, z, w;
        Eigen::Matrix3d R = q2R(x, y, z, w);

        x = msg.transform.translation.x;
        y = msg.transform.translation.y;
        z = msg.transform.translation.z;
        Eigen::Vector3d p;
        p << x, y, z;
        T.block(0, 0, 3, 3) = R;
        T.block(0, 3, 3, 1) = p;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;
        // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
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
    // void blaster_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    // {
    //     // get robot request and store it
    //     if (msg.name == "blaster")
    //     {
    //         blasterPos = (vector_t){msg.x, msg.y, msg.z};
    //         blasterQuat = (quaternion_t){msg.qx, msg.qy, msg.qz, msg.qw};
    //     }
    // }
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
        blasterPos = (vector_t){round(t.transform.translation.x * 100), round(t.transform.translation.y * 100), round(t.transform.translation.z * 100)};

        blasterQuat = (quaternion_t){t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w};
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr col_pub;

    // rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4d T;
    vector_t blasterPos;
    quaternion_t blasterQuat;
    Eigen::Vector4d Tq;
    matrix_msgs::msg::Searchreq request;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pico_sub;
    rclcpp::TimerBase::SharedPtr tf2_timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HPCCollisionDetection>());
    rclcpp::shutdown();
    return 0;
}