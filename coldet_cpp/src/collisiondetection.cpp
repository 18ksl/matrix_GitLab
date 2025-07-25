#include <chrono>
#include <functional>
#include <memory>
#include <string>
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

using namespace std::chrono_literals;

typedef Eigen::Matrix<double, 2, 1> Vector2f;
class CollisionDetection : public rclcpp::Node
{
public:
    CollisionDetection()
        : Node("collision_detection")
    {
        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // Subscribe to Pico status instead of using a timer
        pico_sub = this->create_subscription<std_msgs::msg::Bool>(
            "pico_status", 1, std::bind(&CollisionDetection::pico_callback, this, std::placeholders::_1));

        blaster_sub = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&CollisionDetection::blaster_callback, this, std::placeholders::_1));

        col_pub = this->create_publisher<matrix_msgs::msg::Searchreq>("Search_Request", 1);
    }

private:
    // New callback for Pico status messages
    void pico_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data) {
            check_collisions();
        }
    }
        bool check_cylinder(const std::string &source_frame, double radius, double height, const double z, bool is_effector = false)
        {
            geometry_msgs::msg::TransformStamped t;
            auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                return false;
            }
        };
            if (!lookup_transform("world", source_frame))
                return false;

            Eigen::Vector3d link(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
            Eigen::Vector4d linkq(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
            Eigen::Matrix3d rot;
            rot = q2R(linkq(0), linkq(1), linkq(2), linkq(3));
            Eigen::Vector3d cyl_axis = rot * Eigen::Vector3d(0, 0, 1); // why is this transposed
            Eigen::Vector3d shift = rot * Eigen::Vector3d(0, 0, z);    // why is this transposed

            link += shift;
            // link += shift;
            bool any_hits = false; // Track if any dart hits the effector

            if (check_capsule(link, cyl_axis, radius, height, blasterPos, blasterDir))

            // if (check_capsule(link, cyl_axis, radius, height,
            //                   Eigen::Vector3d(dartlist.dart[g].pos.x, dartlist.dart[g].pos.y, dartlist.dart[g].pos.z),
            //                   Eigen::Vector3d(dartlist.dart[g].vel.x, dartlist.dart[g].vel.y, dartlist.dart[g].vel.z)))
            {
                request.effector = is_effector; // Mark dart as hitting the effector
                if (is_effector)
                {
                    RCLCPP_INFO(this->get_logger(), "End Effector Hit");
                }
                else
                {
                    RCLCPP_INFO(this->get_logger(), "%s Hit", source_frame.c_str());
                }

                any_hits = true; // Record that there's at least one hit
            }

            if (any_hits) // Publish only if there was at least one hit
            {
                // RCLCPP_INFO(this->get_logger(), "g is %d", g);
                (is_effector) ? request.effector = 1 : request.effector = 0;
                return true;
            }
        }
    // Moved timer_callback logic to a separate function that can be called from pico_callback
    void check_collisions()
    {
        geometry_msgs::msg::TransformStamped t;


        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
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


        // Check cylinders
        if (check_cylinder("panda_link7", 0.1+SAFETY_BUFFER, 0.2, -0.1, true)){
            col_pub->publish(request);  // End Effector Cylinder
        } 
        else if (check_cylinder("panda_link5", 0.1+SAFETY_BUFFER, 0.35, -0.35)){
            col_pub->publish(request);   // Third Cylinder
        }
        else if (check_cylinder("panda_link4", 0.05+SAFETY_BUFFER, 0.25, -0.15)){
            col_pub->publish(request);      // Elbow Cylinder
        }
        else if (check_cylinder("panda_link3", 0.125+SAFETY_BUFFER, 0.3, -0.3)){
            col_pub->publish(request);   // Second Cylinder
        }
        // check_cylinder("panda_link1", 0.125, 0.25, -0.15); // Base Cylinder
    }
    bool check_cyl(const Eigen::Vector3d &start, const Eigen::Vector3d &dir, const Eigen::Vector3d &Cpos, const Eigen::Vector4d &Cori, const double r, const double z)
    { // start=blasterPos,end=dir
        // sort out components of 3d into 2d to create a 2d intersection
        // https://stackoverflow.com/questions/1073336/circle-line-segment-collision-detection-algorithm

        Vector2f d, f; // d:direction vector of ray from start to end, f: vector from center circle to ray start
        d << dir(0), dir(1);
        f << start(0) - Cpos(0), start(1) - Cpos(1);

        double a = d.dot(d);
        double b = 2 * f.dot(d);
        double c = f.dot(f) - r * r;

        double disc = b * b - 4 * a * c;
        if (disc < 0)
        {
            return false;
        }
        else
        {
            double t1 = (-b - disc) / (2 * a);
            double t2 = (-b + disc) / (2 * a);
            // What height does the intersection occur?
            double height1 = start(2) + t1 * dir(2);
            double height2 = start(2) + t2 * dir(2);
            // Turn quaternion into rotation matrix and multiply by 0,0,1 to get direction of z axis
            Eigen::Matrix3d R = q2R(Cori(0), Cori(1), Cori(2), Cori(3));
            Eigen::Vector3d z_axis;
            z_axis << 0, 0, z;
            z_axis = R * z_axis;

            if (((height1 <= Cpos(2) + z_axis(2)) && (height1 >= Cpos(2))) || ((height2 <= Cpos(2) + z_axis(2)) && (height2 >= Cpos(2))))
                return true;
            else
                return false;
        }
    }

    bool check_capsule(const Eigen::Vector3d &cb, const Eigen::Vector3d &a, const double r, const double h, const Eigen::Vector3d &o, const Eigen::Vector3d &n)
    {
        // The following function was developed based on the logic provided by:
        // https://en.wikipedia.org/wiki/Line-cylinder_intersection
        // Let cb be the cylinder base,
        // Let a be the cylinder axis,
        // Let r be the cylinder radius,
        // Let h be the cylinder height

        // Let n be the unit vector (direction) of the line
        // Let d be the distance from the origin
        // Let o be a point that the line passes through (use location of blaster)
        // get rid of low vel darts
        if ((n.block(0, 0, 3, 1).norm() < 0.005))
            return false;

        Eigen::Vector3d b;
        b = cb - o; // b is the distance between the cylinder base and the blaster

        // Equation of line is p = o + n * d

        // Let d represent the distance at which the line intersects the cylinder

        double disc;
        disc = (n.cross(a)).dot(n.cross(a)) * r * r - a.dot(a) * pow(b.dot(n.cross(a)), 2);

        if (disc < 0)
        {
            return false;
        }

        double dist1, dist2;
        // Possible solutions for solving quadratic equation
        dist1 = ((n.cross(a)).dot(b.cross(a)) + sqrt(disc)) / ((n.cross(a)).dot(n.cross(a)));
        dist2 = ((n.cross(a)).dot(b.cross(a)) - sqrt(disc)) / ((n.cross(a)).dot(n.cross(a)));
        // Solve for t to see if it is within the height
        double t1, t2;
        t1 = a.dot(n * dist1 - b);
        t2 = a.dot(n * dist2 - b);

        if ((0 <= t1) && (t1 <= h))
        {
            return true;
        }
        else if ((0 <= t2) && (t2 <= h))
        {
            return true;
        }
        // If these statements return true, the line passes through the side of the cylinder
        // Need to check the end caps, which are modeled as flat planes
        // Let c1 and c2 be the planar surfaces at the end of the cylinder
        Eigen::Vector3d c1, c2;
        c1 = b;
        c2 = b + a * h;

        double d1, d2;
        d1 = a.dot(c1) / a.dot(n);
        d2 = a.dot(c2) / a.dot(n);
        if ((n * d1 - c1).dot(n * d1 - c1) < r * r)
        {
            return true;
        }
        else if ((n * d2 - c2).dot(n * d2 - c2) < r * r)
        {

            return true;
        }
        else
        {
            return false;
        }
    }

    bool check_sphere(const Eigen::Vector3d &E, const Eigen::Vector3d &d, const Eigen::Vector3d &C, const double r)
    {
        // E starting point of ray
        // d direction of ray
        // C center of sphere
        // r radius of sphere
        Eigen::Vector3d f;

        f << E - C;
        double a = d.dot(d);
        double b = 2 * f.dot(d);
        double c = f.dot(f) - r * r;

        double disc = b * b - 4 * a * c;
        if (disc < 0)
        {
            return false;
        }
        else
        {
            return true;
        }
    }

    bool check_circle(double xa, double ya, double xc, double yc, double r)
    {
        return ((xa - xc) * (xa - xc) + (ya - yc) * (ya - yc)) < r * r;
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
    void blaster_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        // get robot request and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z;
            Eigen::Vector3d v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr col_pub;

    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4d T;
    Eigen::Vector3d blasterPos, blasterDir;
    Eigen::Vector4d Tq;
    matrix_msgs::msg::Searchreq request;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr pico_sub;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CollisionDetection>());
    rclcpp::shutdown();
    return 0;
}