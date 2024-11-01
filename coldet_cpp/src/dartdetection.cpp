#include <chrono>
#include <functional>
#include <memory>
#include <regex>
#include <string>
#include "tf2/exceptions.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "geometry_msgs/msg/transform_stamped.hpp"
// #include "coldet_cpp/msg/dart.hpp"
#include "coldet_cpp/msg/dartlist.hpp"
#include "messages_cpp/msg/searchreq.hpp"
#include "messages_cpp/msg/objectros.hpp"

using namespace std::chrono_literals;

typedef Eigen::Matrix<float, 2, 1> Vector2f;
typedef Eigen::Matrix<double, 3, 1> Vector3d;

class DartDetection : public rclcpp::Node
{
public:
    DartDetection()
        : Node("dart_detection")
    {

        tf_buffer_ =
            std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ =
            std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        timer_ = this->create_wall_timer(
            1ms, std::bind(&DartDetection::timer_callback, this));

        subscription_ = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&DartDetection::dart_callback, this, std::placeholders::_1));

        dart_pub = this->create_publisher<coldet_cpp::msg::Dartlist>("Detected_Dartlist", 1);

        col_pub = this->create_publisher<messages_cpp::msg::Searchreq>("Search_Request", 1);
        // dartlist.length = 1;
    }

private:
    void timer_callback()
    {
        /* This function checks for collisions between darts and the robot at a rate of 1kHz as specified in initialization of the timer.
         */
        // std::string msg;
        geometry_msgs::msg::TransformStamped t;
        messages_cpp::msg::Searchreq request;

        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                RCLCPP_INFO(this->get_logger(), "Could not transform: %s", ex.what());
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
        };

        // Get end effector location (panda_link8)
        if (!lookup_transform("panda_link0", "panda_link7"))
            return;

        set_request_positions();

        // First Cylinder: Base link 0
        Eigen::Vector3d link = -1 * T.block(0, 0, 3, 3).transpose() * T.block(0, 3, 3, 1);     // xyz position of base
        Eigen::Vector3d cyl_axis = T.block(0, 0, 3, 3).transpose() * Eigen::Vector3d(0, 1, 0); // Cylinder axis
        if (dart_check_cyl(link, cyl_axis, 0.12, 0.25))
        {
            RCLCPP_INFO(this->get_logger(), "Base Hit!");

            request.effector = false;
            col_pub->publish(request);
        }

        // Helper to check additional cylinders
        auto check_cylinder = [&](const std::string &source_frame, double radius, double height, bool is_effector = false)
        {
            if (!lookup_transform("world", source_frame))
                return;

            link << t.transform.translation.x, t.transform.translation.y, t.transform.translation.z;
            Eigen::Vector4d linkq(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
            cyl_axis = q2R(linkq(0), linkq(1), linkq(2), linkq(3)).block(0, 0, 3, 3).transpose() * Eigen::Vector3d(0, 0, 1);

            if (dart_check_cyl(link, cyl_axis, radius, height))
            {
                RCLCPP_INFO(this->get_logger(), "%s Hit!", source_frame.c_str());

                request.effector = is_effector;
                col_pub->publish(request);
            }
        };

        // Check additional cylinders
        check_cylinder("panda_link3", 0.125, 0.3);     // Second Cylinder
        check_cylinder("panda_link5", 0.125, 0.5);     // Third Cylinder
        check_cylinder("panda_link4", 0.12, 0.25);     // Elbow Cylinder
        check_cylinder("panda_link7", 0.1, 0.2, true); // End Effector Cylinder

        dart_pub->publish(dartlist);
    }
    bool check_cyl(const Eigen::Vector3d &start, const Eigen::Vector3d &dir, const Eigen::Vector3d &Cpos, const Eigen::Vector4f &Cori, const float r, const float z)
    { // start=dartPos,end=dir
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

    bool dart_check_cyl(const Eigen::Vector3d &cb, const Eigen::Vector3d &a, const double r, const double h /*, const Eigen::Vector3d &o, const Eigen::Vector3d &n, const double acc*/)
    {
        // The following function was developed based on the logic provided by:
        // https://en.wikipedia.org/wiki/Line-cylinder_intersection
        // Let cb be the cylinder base,
        // Let a be the cylinder axis,
        // Let r be the cylinder radius,
        // Let h be the cylinder height

        // Let o be a point that the line passes through (use location of dart)
        // Let n be the velocity (direction) of the parabola
        // Let acc be the acceleration of the line in z component

        Eigen::Vector3d b;
        Eigen::Vector3d o;
        Eigen::Vector3d n;
        Eigen::Vector3d cross_na;
        Eigen::Vector3d c1;
        Eigen::Vector3d c2;
        Eigen::Vector3d intersection_point;

        double dot_cross, dot_b_cross, disc, dist1, dist2, t1, t2, t_crit, A, B, C, acc;
        for (int i = 0; i < dartlist.length; i++)
        {
            // what is o? what is n? depends on which dart it is
            n << dartlist.dart[i].vel.x, dartlist.dart[i].vel.y, dartlist.dart[i].vel.z;
            if (n.norm() < 1E-10)
                continue;
            o << dartlist.dart[i].pos.x, dartlist.dart[i].pos.y, dartlist.dart[i].pos.z;
            acc = dartlist.dart[i].acc.z;

            // RCLCPP_INFO(this->get_logger(), "o is %f %f %f", o(0), o(1), o(2));

            // RCLCPP_INFO(this->get_logger(), "n is %f %f %f", n(0), n(1), n(2));

            b = cb - o; // b is the distance between the cylinder base and the dart

            // Cross product between n and a
            cross_na = n.cross(a);
            dot_cross = cross_na.dot(cross_na);
            dot_b_cross = b.cross(a).dot(cross_na);

            // First, since the x and y components are linear, just flatten the intersection to 2D to determine if there is a collision along an infinite length cylinder

            // Let dist1 and dist2 represent the distances at which the line intersects the cylinder
            // By calculating and checking the discriminant, we remove imaginary solutions

            // Discriminant for quadratic equation
            disc = dot_cross * r * r - a.dot(a) * pow(dot_b_cross, 2);
            if (disc < 0)
            {
                // RCLCPP_INFO(this->get_logger(), "disc < 0");
                return false; // No real solutions, no intersection
            }

            dist1 = (dot_b_cross + sqrt(disc)) / dot_cross;
            dist2 = (dot_b_cross - sqrt(disc)) / dot_cross;

            // Once we've determined that there is an intersection, we need to check if its within the bounds of the actual cylinder that we care about

            // Check if the intersections are within the cylinder height
            t1 = a.dot(n * dist1 - b);
            t2 = a.dot(n * dist2 - b);

            // Here we also need to determine if the maximum height of the parabola is within the cylinder since it travels in an arc, so solve for t_crit

            // Solve for the critical point where the parabola's maximum height might occur
            t_crit = 0;
            if (acc != 0)
            {
                t_crit = -n(2) / acc;
            }

            // Check if either intersection or the critical point is within the height bounds
            if ((0 <= t1 && t1 <= h) || (0 <= t2 && t2 <= h) || (0 <= t_crit && t_crit <= h))
            {
                return true;
            }

            // If these statements return true, the line passes through the side of the cylinder
            // Need to check the end caps, which are modeled as flat planes
            // Let c1 and c2 be the planar surfaces at the end of the cylinder
            c1 = b;         // Base end cap
            c2 = b + a * h; // Top end cap

            // Let A,B and C be the scalar values for a parabola A*t^2 + B*t + C
            // Parabola coefficients for z component
            A = a(2) * acc / 2;
            B = a(0) * n(0) + a(1) * n(1) + a(2) * n(2);
            C = a.dot(o - c1);

            disc = B * B - 4 * A * C;
            if (disc < 0)
            {
                // RCLCPP_INFO(this->get_logger(), "disc < 0 during parabola");
                return false;
            }
            // Check intersection points for end caps
            t1 = (-B + sqrt(disc)) / (2 * A);
            t2 = (-B - sqrt(disc)) / (2 * A);

            intersection_point << o(0) + n(0) * t1, o(1) + n(1) * t1, o(2) + n(2) * t1 + acc * t1 * t1;
            if ((intersection_point - c1).dot(intersection_point - c1) < r * r)
            {
                return true;
            }

            intersection_point << o(0) + n(0) * t2, o(1) + n(1) * t2, o(2) + n(2) * t2 + acc * t2 * t2;
            if ((intersection_point - c2).dot(intersection_point - c2) < r * r)
            {
                return true;
            }
        }
        // RCLCPP_INFO(this->get_logger(), "still no intersection idk");

        return false; // No intersection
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
        float n2 = w * w + x * x + y * y + z * z;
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
        float x = msg.transform.rotation.x;
        float y = msg.transform.rotation.y;
        float z = msg.transform.rotation.z;
        float w = msg.transform.rotation.w;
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
    const Eigen::Vector3d qv(float x, float y, float z, float w, const Eigen::Vector3d &vin)
    {
        Eigen::Vector3d vout, q, a, b;
        q << x, y, z;
        a = q.cross(vin);
        a = a + w * vin;
        b = q.cross(a);
        vout = vin + 2 * b;
        return vout;
    }
    void dart_callback(const messages_cpp::msg::Objectros &msg)
    {
        // Listens to stream from ViconSystem and adds it to the dartlist

        // Regex to match "dart" followed by digits
        const std::regex reg("dart_\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            for (int i = 0; i < 10; i++)
            { // if this dart exists in the list, update it
                // RCLCPP_INFO(this->get_logger(), "dartlist dart name %s msg name %s", dartlist.dart[i].name.c_str(), msg.name.c_str());

                if (dartlist.dart[i].name == msg.name)
                {
                    // RCLCPP_INFO(this->get_logger(), "found");

                    dartlist.dart[i].pos.x = msg.x;
                    dartlist.dart[i].pos.y = msg.y;
                    dartlist.dart[i].pos.z = msg.z;

                    dartlist.dart[i].vel.x = msg.vx;
                    dartlist.dart[i].vel.y = msg.vy;
                    dartlist.dart[i].vel.z = msg.vz;

                    dartlist.dart[i].acc.x = msg.ax;
                    dartlist.dart[i].acc.y = msg.ay;
                    dartlist.dart[i].acc.z = msg.az;

                    break; // Exit early as we've found the dart
                }
                else if (dartlist.dart[i].name.empty())
                { // since its not in the list, add it
                    // RCLCPP_INFO(this->get_logger(), "empty");

                    dartlist.dart[i].name = msg.name;

                    dartlist.dart[i].pos.x = msg.x;
                    dartlist.dart[i].pos.y = msg.y;
                    dartlist.dart[i].pos.z = msg.z;

                    dartlist.dart[i].vel.x = msg.vx;
                    dartlist.dart[i].vel.y = msg.vy;
                    dartlist.dart[i].vel.z = msg.vz;

                    dartlist.dart[i].acc.x = msg.ax;
                    dartlist.dart[i].acc.y = msg.ay;
                    dartlist.dart[i].acc.z = msg.az;
                    dartlist.length++;

                    break;
                }
            }
            if (!timer_active_)
            {
                RCLCPP_INFO(this->get_logger(), "Start Timer");

                timer_ = this->create_wall_timer(
                    10ms, std::bind(&DartDetection::timer_callback, this));
                timer_active_ = true;
            }
        }

        // RCLCPP_INFO(this->get_logger(), "Dartlist length %d", dartlist.length);
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<messages_cpp::msg::Searchreq>::SharedPtr col_pub;
    rclcpp::Publisher<coldet_cpp::msg::Dartlist>::SharedPtr dart_pub;

    rclcpp::Subscription<messages_cpp::msg::Objectros>::SharedPtr subscription_;
    coldet_cpp::msg::Dartlist dartlist;
    Eigen::Matrix4d T;
    bool timer_active_ = false;

    // Eigen::Vector3d dartPos, dartDir;
    Eigen::Vector4d Tq;
    // std::array<darts_t, 10> darts;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DartDetection>());
    rclcpp::shutdown();
    return 0;
}