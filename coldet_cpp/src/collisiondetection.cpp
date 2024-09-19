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
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "messages_cpp/msg/objectros.hpp"
#include "messages_cpp/msg/searchreq.hpp"
#include "hpc_comm/constants.hpp"

using namespace std::chrono_literals;

typedef Eigen::Matrix<float, 2, 1> Vector2f;
typedef Eigen::Matrix<double, 3, 1> Vector3d;
typedef Eigen::Matrix<double, 4, 1> Vector4d;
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

        timer_ = this->create_wall_timer(
            1ms, std::bind(&CollisionDetection::timer_callback, this));

        blaster_sub = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&CollisionDetection::blaster_callback, this, std::placeholders::_1));

        col_pub = this->create_publisher<messages_cpp::msg::Searchreq>("Search_Request", 1);

#ifdef DYNAMIC
        RCLCPP_INFO(this->get_logger(), "DYNAMIC INITIALIZATION");

        timer_ = this->create_wall_timer(
            5000ms, std::bind(&CollisionDetection::swap, this));

        // RCLCPP_INFO(this->get_logger(), "init start: %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);
        // RCLCPP_INFO(this->get_logger(), "init target: %f %f %f", (request.target.position.x), (request.target.position.y), (request.target.position.z));
        flip = false;
        swap();

#endif
    }

private:
#ifdef DYNAMIC
    void swap()
    {

        if (flip)
        {
            target_loc << 30, -30, 60;
            flip = false;
        }
        else
        {
            target_loc << 30, 30, 60;
            flip = true;
        }

        RCLCPP_INFO(this->get_logger(), "SWAP");
        // RCLCPP_INFO(this->get_logger(), "start: %f %f %f", start_loc(0), start_loc(1), start_loc(2));
        // RCLCPP_INFO(this->get_logger(), "target: %f %f %f", target_loc(0), target_loc(1), target_loc(2));

        messages_cpp::msg::Searchreq request;

        geometry_msgs::msg::TransformStamped t;

        // Get end effector location using ROS TF2
        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        q << t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w;

        request.start.position.x = t.transform.translation.x * 100;
        request.start.position.y = t.transform.translation.y * 100;
        request.start.position.z = t.transform.translation.z * 100;

        request.target.position.x = target_loc(0);
        request.target.position.y = target_loc(1);
        request.target.position.z = target_loc(2);

        request.start.orientation.x = q(0);
        request.start.orientation.y = q(1);
        request.start.orientation.z = q(2);
        request.start.orientation.w = q(3);

        request.target.orientation.x = q(0);
        request.target.orientation.y = q(1);
        request.target.orientation.z = q(2);
        request.target.orientation.w = q(3);
        request.effector = false;

        // RCLCPP_INFO(this->get_logger(), "dynamic start: %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);
        // RCLCPP_INFO(this->get_logger(), "dynamic target: %f %f %f", (request.target.position.x), (request.target.position.y), (request.target.position.z));

        col_pub->publish(request);
    }
#endif
    void timer_callback()
    {
        // std::string msg;
        geometry_msgs::msg::TransformStamped t;
        messages_cpp::msg::Searchreq request;

        // Get end effector location using ROS TF2
        try
        {
            t = tf_buffer_->lookupTransform("panda_link0", "panda_link8", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        // Create a search request message with the desired start and target position of the end effector
        request.start.position.x = t.transform.translation.x * 100;
        request.start.position.y = t.transform.translation.y * 100;
        request.start.position.z = t.transform.translation.z * 100;
#ifndef DYNAMIC
        request.target.position.x = t.transform.translation.x * 100;
        request.target.position.y = t.transform.translation.y * 100;
        request.target.position.z = t.transform.translation.z * 100;
#endif
        // If DYNAMIC, override previous request target position
#ifdef DYNAMIC
        request.target.position.x = target_loc(0);
        request.target.position.y = target_loc(1);
        request.target.position.z = target_loc(2);
#endif

        request.start.orientation.x = t.transform.rotation.x;
        request.start.orientation.y = t.transform.rotation.y;
        request.start.orientation.z = t.transform.rotation.z;
        request.start.orientation.w = t.transform.rotation.w;

#ifndef DYNAMIC
        request.target.orientation.x = t.transform.rotation.x;
        request.target.orientation.y = t.transform.rotation.y;
        request.target.orientation.z = t.transform.rotation.z;
        request.target.orientation.w = t.transform.rotation.w;
#endif

#ifdef DYNAMIC
        request.target.orientation.x = q(0);
        request.target.orientation.y = q(1);
        request.target.orientation.z = q(2);
        request.target.orientation.w = q(3);

#endif
        // RCLCPP_INFO(this->get_logger(), "request position %f %f %f", request.start.position.x, request.start.position.y, request.start.position.z);

        // First Cylinder--------------------------------------------
        //  Create cylinder 1 at link 0
        Eigen::Vector3f link = -1 * T.block(0, 0, 3, 3).transpose() * T.block(0, 3, 3, 1); // vector to xyz position of base
        // RCLCPP_INFO(this->get_logger(), "coldet %f %f %f", link0(0), link0(1), link0(2));

        Eigen::Vector4f linkq = R2q(T.block(0, 0, 3, 3).transpose());

        Eigen::Vector3f cyl_axis;
        cyl_axis << 0, 1, 0;
        cyl_axis << T.block(0, 0, 3, 3).transpose() * cyl_axis;

        // Send link0 cylinder to be checked if it is colliding with the blaster's direction
        if (check_capsule(link, cyl_axis, 0.12, 0.25, blasterPos, blasterDir))
        {
            // RCLCPP_INFO(this->get_logger(), "CYLINDER 1");
            request.effector = false;
            col_pub->publish(request);
        }

        // Second Cylinder --------------------------------------------
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link3", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        linkq << t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w;

        cyl_axis << 0, 0, 1;
        cyl_axis << q2R(linkq(0), linkq(1), linkq(2), linkq(3)).block(0, 0, 3, 3).transpose() * cyl_axis;
        if (check_capsule(link, cyl_axis, 0.125, 0.3, blasterPos, blasterDir))
        {
            request.effector = false;

            // RCLCPP_INFO(this->get_logger(), "CYLINDER 2");
            col_pub->publish(request);
        }

        // Third Cylinder--------------------------------------------
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link5", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        linkq << t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w;

        cyl_axis << 0, 0, 1;
        cyl_axis << q2R(linkq(0), linkq(1), linkq(2), linkq(3)).block(0, 0, 3, 3).transpose() * cyl_axis;
        if (check_capsule(link, cyl_axis, 0.125, 0.5, blasterPos, blasterDir))
        {
            request.effector = false;

            // RCLCPP_INFO(this->get_logger(), "CYLINDER 3 COLLISION");
            col_pub->publish(request);
        }

        // Elbow Cylinder//////////////////////////////////////////////////////////////////////////////////////////////

        // Note: Same as 2nd and 3rd cylinders
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link4", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        if (check_capsule(link, cyl_axis, 0.12, 0.25, blasterPos, blasterDir))
        {
            request.effector = false;

            // RCLCPP_INFO(this->get_logger(), "CYLINDER 3 COLLISION");
            col_pub->publish(request);
        }

        // End Effector Cylinder//////////////////////////////////////////////////////////////////////////////////////////////

        // Note: Same as 2nd and 3rd cylinders
        try
        {
            t = tf_buffer_->lookupTransform("world", "panda_link7", tf2::TimePoint(), 0ms);
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_INFO(this->get_logger(), "Could not transform: %s",
                        ex.what());
            return;
        }

        link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
        if (check_capsule(link, cyl_axis, 0.1, 0.2, blasterPos, blasterDir))
        {
            request.effector = true;

            // RCLCPP_INFO(this->get_logger(), "CYLINDER 3 COLLISION");
            col_pub->publish(request);
        }
    }
    bool check_cyl(const Eigen::Vector3f &start, const Eigen::Vector3f &dir, const Eigen::Vector3f &Cpos, const Eigen::Vector4f &Cori, const float r, const float z)
    { // start=blasterPos,end=dir
        // sort out components of 3d into 2d to create a 2d intersection
        // https://stackoverflow.com/questions/1073336/circle-line-segment-collision-detection-algorithm

        Vector2f d, f; // d:direction vector of ray from start to end, f: vector from center circle to ray start
        d << dir(0), dir(1);
        f << start(0) - Cpos(0), start(1) - Cpos(1);

        float a = d.dot(d);
        float b = 2 * f.dot(d);
        float c = f.dot(f) - r * r;

        float disc = b * b - 4 * a * c;
        if (disc < 0)
        {
            return false;
        }
        else
        {
            float t1 = (-b - disc) / (2 * a);
            float t2 = (-b + disc) / (2 * a);
            // What height does the intersection occur?
            float height1 = start(2) + t1 * dir(2);
            float height2 = start(2) + t2 * dir(2);
            // Turn quaternion into rotation matrix and multiply by 0,0,1 to get direction of z axis
            Eigen::Matrix3f R = q2R(Cori(0), Cori(1), Cori(2), Cori(3));
            Eigen::Vector3f z_axis;
            z_axis << 0, 0, z;
            z_axis = R * z_axis;

            if (((height1 <= Cpos(2) + z_axis(2)) && (height1 >= Cpos(2))) || ((height2 <= Cpos(2) + z_axis(2)) && (height2 >= Cpos(2))))
                return true;
            else
                return false;
        }
    }

    bool check_capsule(const Eigen::Vector3f &cb, const Eigen::Vector3f &a, const float r, const float h, const Eigen::Vector3f &o, const Eigen::Vector3f &n)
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

        Eigen::Vector3f b;
        b = cb - o; // b is the distance between the cylinder base and the blaster

        // Equation of line is p = o + n * d

        // Let d represent the distance at which the line intersects the cylinder

        float disc;
        disc = (n.cross(a)).dot(n.cross(a)) * r * r - a.dot(a) * pow(b.dot(n.cross(a)), 2);

        if (disc < 0)
        {
            return false;
        }

        float dist1, dist2;
        // Possible solutions for solving quadratic equation
        dist1 = ((n.cross(a)).dot(b.cross(a)) + sqrt(disc)) / ((n.cross(a)).dot(n.cross(a)));
        dist2 = ((n.cross(a)).dot(b.cross(a)) - sqrt(disc)) / ((n.cross(a)).dot(n.cross(a)));
        // Solve for t to see if it is within the height
        float t1, t2;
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
        Eigen::Vector3f c1, c2;
        c1 = b;
        c2 = b + a * h;

        float d1, d2;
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

    bool check_sphere(const Eigen::Vector3f &E, const Eigen::Vector3f &d, const Eigen::Vector3f &C, const float r)
    {
        // E starting point of ray
        // d direction of ray
        // C center of sphere
        // r radius of sphere
        Eigen::Vector3f f;

        f << E - C;
        float a = d.dot(d);
        float b = 2 * f.dot(d);
        float c = f.dot(f) - r * r;

        float disc = b * b - 4 * a * c;
        if (disc < 0)
        {
            return false;
        }
        else
        {
            return true;
        }
    }

    bool check_circle(float xa, float ya, float xc, float yc, float r)
    {
        return ((xa - xc) * (xa - xc) + (ya - yc) * (ya - yc)) < r * r;
    }

    const Eigen::Vector4f R2q(const Eigen::Matrix3f &R)
    {
        float w, x, y, z;

        w = 0.5 * std::sqrt(std::max(1 + R(0, 0) + R(1, 1) + R(2, 2), static_cast<float>(0)));
        x = 0.5 * std::sqrt(std::max(1 + R(0, 0) - R(1, 1) - R(2, 2), static_cast<float>(0)));
        y = 0.5 * std::sqrt(std::max(1 - R(0, 0) + R(1, 1) - R(2, 2), static_cast<float>(0)));
        z = 0.5 * std::sqrt(std::max(1 - R(0, 0) - R(1, 1) + R(2, 2), static_cast<float>(0)));

        if (R(2, 1) < R(1, 2))
            x = -x;
        if (R(0, 2) < R(2, 0))
            y = -y;
        if (R(1, 0) < R(0, 1))
            z = -z;

        Eigen::Vector4f q;
        q << w, x, y, z;
        return q;
    }
    const Eigen::Matrix3f q2R(float x, float y, float z, float w)
    {
        float n2 = w * w + x * x + y * y + z * z;
        Eigen::Matrix3f R;
        Eigen::Matrix3f r;
        r << -y * y - z * z,
            x * y - w * z,
            x * z + w * y,
            x * y + w * z,
            -x * x - z * z,
            y * z - w * x,
            x * z - w * y,
            y * z + w * x,
            -x * x - y * y;
        R = Eigen::Matrix3f::Identity() + (2 / n2) * r;
        return R;
    }

    void tf_callback(const geometry_msgs::msg::TransformStamped &msg)
    {
        // Get the registration transform and store in T
        float x = msg.transform.rotation.x;
        float y = msg.transform.rotation.y;
        float z = msg.transform.rotation.z;
        float w = msg.transform.rotation.w;
        Tq << x, y, z, w;
        Eigen::Matrix3f R = q2R(x, y, z, w);

        x = msg.transform.translation.x;
        y = msg.transform.translation.y;
        z = msg.transform.translation.z;
        Eigen::Vector3f p;
        p << x, y, z;
        T.block(0, 0, 3, 3) = R;
        T.block(0, 3, 3, 1) = p;
        T.block(3, 0, 1, 4) << 0, 0, 0, 1;
        // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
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
    void blaster_callback(const messages_cpp::msg::Objectros &msg)
    {
        // get robot request and store it
        if (msg.name == "blaster")
        {
            blasterPos << msg.x, msg.y, msg.z;
            Eigen::Vector3f v(0, 1, 0); // forward unit vector of blaster
            blasterDir = qv(msg.qx, msg.qy, msg.qz, msg.qw, v);
        }
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<messages_cpp::msg::Searchreq>::SharedPtr col_pub;
    rclcpp::Subscription<messages_cpp::msg::Objectros>::SharedPtr blaster_sub;
    Eigen::Matrix4f T;
    Eigen::Vector3f blasterPos, blasterDir;
    Eigen::Vector4f Tq;
#ifdef DYNAMIC
    Eigen::Vector3d start_loc;
    Eigen::Vector3d target_loc;
    Eigen::Vector4d q;
    bool flip;
#endif
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CollisionDetection>());
    rclcpp::shutdown();
    return 0;
}