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
#include "hpc_comm/hpc/pathgen.h"
#include "libcomm/util/linalg.h"
#include "libcomm/structs/grid.h"

    // #include "libcomm/util/linalg.h"

// #include "libcomm/structs/grid.h"
// #include "libcomm/defs/coordinates.h"
// #include "libcomm/defs/definitions.h"
// unsigned int inArm(struct pose *pPose);
}
#include "hpc_comm/hpc/collision.h"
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
        // request.array.resize(SIZE_X*SIZE_Y*SIZE_Z*ELBOW_POSITIONS,1);
        // request.len=SIZE_X*SIZE_Y*SIZE_Z*ELBOW_POSITIONS;    

    }

private:

    // void ray_points(vector_t ray_og, quaternion_t ray_quat, pose_t *pPose, matrix_msgs::msg::Searchreq &request)
    void ray_points(vector_t ray_og, quaternion_t ray_quat, pose_t *pPose)

    {
        #ifdef LOGGING
        //prepare writing to file
        FILE *f = fopen("/home/mithril/franka_ros2_ws/src/coldet_cpp/src/hpc_coldet_blaster_voxels.txt", "w");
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
        vector_t val;
        vector_t val_rounded;
        vector_t val_prev={0,0,0};
        const int pi_segments=10;
        //make cylinder
        //apply dot product to the quaternion basis to create a cylinder along the ray_ort vector
        // using the equation of a cylinder <r cost, r sint, h>
        // but we apply it along the quaternion y axis
        double h_step = 1.0/(std::max(fabs(q_y.x),std::max(fabs(q_y.y),fabs(q_y.z))));
        cartesian_t max = {SIZE_X, SIZE_Y, SIZE_Z};
        for (int h = 0; h < BLASTER_LENGTH; h+=h_step)
        {
            for(int r=0;r<BLASTER_RADIUS;r++){
                for(int i=0;i<BLASTER_PI_SEGMENTS;i++){
                    double t=(2*M_PI*i/BLASTER_PI_SEGMENTS)+(((r%2)*M_PI)/2);
                    
                    // int idx=h*(BLASTER_RADIUS*pi_segments)+(r*pi_segments+i);

                    val.x=(q_x.x*r*cos(t))+(q_z.x*r*sin(t))+(q_y.x*h) + ray_og.x;
                    val.y=(q_x.y*r*cos(t))+(q_z.y*r*sin(t))+(q_y.y*h) + ray_og.y;
                    val.z=(q_x.z*r*cos(t))+(q_z.z*r*sin(t))+(q_y.z*h) + ray_og.z;
                    if ((val.x < -SIZE_X / 2 )|| (val.x > (SIZE_X / 2)-1) || (val.y < -SIZE_Y / 2 )|| (val.y > (SIZE_Y / 2)-1 )|| (val.z < 0) || (val.z > SIZE_Z-1)) continue;
                    val_rounded = (vector_t){round(val.x), round(val.y), round(val.z)};

                    if(val_rounded.x == val_prev.x && val_rounded.y == val_prev.y && val_rounded.z == val_prev.z){
                        continue;
                    }
                    pPose->invalid_points[pPose->n_invalid_points++] = val_rounded;
                    // request.array[grid_robot_position_to_index(val_rounded, max)] = 0;
                    // RCLCPP_INFO(this->get_logger(), "Point %f %f %f", val_rounded.x, val_rounded.y, val_rounded.z);
                    #ifdef LOGGING
                    fprintf(f, "%0.1f, %0.1f, %0.1f\n", val_rounded.x, val_rounded.y, val_rounded.z);
                    #endif
                    val_prev = val_rounded;
                    
                    
                }
            }
            
        }
        #ifdef LOGGING
        fclose(f);
        #endif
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
        auto start_time = std::chrono::high_resolution_clock::now();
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
        // pPose->splines[0] = (vector_t){0, 0, 33.3};

        // Links we want to get transforms for
        const char* links[] = {"panda_link1", "panda_link3", "panda_link5_shifted", "panda_link5", "panda_link7", "panda_link8"};
        
        // Get transforms for each link
        for (int i = 0; i < 6; i++) {
            if (!lookup_transform("panda_link0", links[i]))
                return;
            pPose->gimbals[i] = (vector_t){
                t.transform.translation.x * 100,
                t.transform.translation.y * 100,
                t.transform.translation.z * 100
            };
            // RCLCPP_INFO(this->get_logger(), "Link %d position %f %f %f", i + 1, pPose->splines[i + 1].x, pPose->splines[i + 1].y, pPose->splines[i + 1].z);
        }

        //print splines
        // for (int i = 0; i < 6; i++) {
            // RCLCPP_INFO(this->get_logger(), "Gimbal %d: %f %f %f", i, pPose->gimbals[i].x, pPose->gimbals[i].y, pPose->gimbals[i].z);
        // }
        //assign voxels to pose struct
        // ray_points(blasterPos, blasterQuat, pPose, request);
        ray_points(blasterPos, blasterQuat, pPose);
        RCLCPP_INFO(this->get_logger(), "Number of invalid points: %d", pPose->n_invalid_points);

        // map_to_origin(pPose);
        

        int n_cols = inArm(pPose);

    // map_to_origin(pPose);
    // set_major_bounds(pPose);
    // set_minor_bounds(pPose);
    // set_transforms(pPose);

    // vector_t point;
    // for (int i = 0; i < pPose->n_invalid_points; i++)
    // {
    //     point = pPose->invalid_points[i];

    //     // Check if the point is within the major bounds
    //     if ((point.x < pPose->major_lims.min.x) || (point.y < pPose->major_lims.min.y) || (point.z < pPose->major_lims.min.z) ||
    //         (point.x > pPose->major_lims.max.x) || (point.y > pPose->major_lims.max.y) || (point.z > pPose->major_lims.max.z))
    //     {
    //         continue;  // Point is not within the major bounds
    //     }

    //     if (inSpline(pPose, point))
    //     {
    //         // return 1; // point is in the arm
    //         // RCLCPP_INFO(this->get_logger(), "Collision detected");
    //     }
    // }

        if(n_cols!=0){
            request.len = (int16_t)pPose->n_invalid_points;
            auto end_time = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
            RCLCPP_INFO(this->get_logger(), "Took %lld milliseconds to check collisions", duration.count());
            RCLCPP_INFO(this->get_logger(), "Collision detected");
            request.effector= (pPose->collision_location==4);
            col_pub->publish(request);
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

    // void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    // {
    //     // Get the registration transform and store in T
    //     double x = msg.transform.rotation.x;
    //     double y = msg.transform.rotation.y;
    //     double z = msg.transform.rotation.z;
    //     double w = msg.transform.rotation.w;
    //     Tq << x, y, z, w;
    //     Eigen::Matrix3d R = q2R(x, y, z, w);

    //     x = msg.transform.translation.x;
    //     y = msg.transform.translation.y;
    //     z = msg.transform.translation.z;
    //     Eigen::Vector3d p;
    //     p << x, y, z;
    //     T.block(0, 0, 3, 3) = R;
    //     T.block(0, 3, 3, 1) = p;
    //     T.block(3, 0, 1, 4) << 0, 0, 0, 1;
    //     // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
    // }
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
    // Eigen::Matrix4d T;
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