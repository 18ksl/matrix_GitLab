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
#include "matrix_msgs/msg/dart.hpp"
#include "matrix_msgs/msg/dartlist.hpp"
#include "matrix_msgs/msg/searchreq.hpp"
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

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
            10ms, std::bind(&DartDetection::timer_callback, this));

        subscription_ = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&DartDetection::dart_callback, this, std::placeholders::_1));

        dart_pub = this->create_publisher<matrix_msgs::msg::Dartlist>("Detected_Dartlist", 1);

        col_pub = this->create_publisher<matrix_msgs::msg::Searchreq>("Search_Request", 1);

        marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("dart_check", 1);

        cyl_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("cyl_check", 1);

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
        }
    }

private:
    void dart_check(int i, double t)
    {
        // if (!dartlist.dart[i].name.empty())
        // {
        //     visualization_msgs::msg::Marker marker;

        //     marker.header.frame_id = "world";
        //     marker.action = 0;
        //     marker.type = visualization_msgs::msg::Marker::CUBE;
        //     marker.scale.x = 0.01;
        //     marker.scale.y = 0.01;
        //     marker.scale.z = 0.01;
        //     marker.color.g = 0.0f;
        //     marker.color.a = 1.0;
        //     marker.pose.orientation.x = 0;
        //     marker.pose.orientation.y = 0;
        //     marker.pose.orientation.z = 0;
        //     marker.pose.orientation.w = 1;

        //     marker.id = stoi(dartlist.dart[i].name.substr(5)) + 5;
        //     marker.header.stamp = this->get_clock()->now();
        //     marker.color.r = 1.0f - (0.1 * i);
        //     marker.color.b = 0.0f + (0.1 * i);

        //     marker.pose.position.x = dartlist.dart[i].pos.x + t * dartlist.dart[i].vel.x;
        //     marker.pose.position.y = dartlist.dart[i].pos.y + t * dartlist.dart[i].vel.y;
        //     marker.pose.position.z = dartlist.dart[i].pos.z + t * dartlist.dart[i].vel.z + 0.5 * t * t * dartlist.dart[i].acc.z;

        //     marker_pub->publish(marker);
        // }
    }
    void timer_callback()
    {
        auto start_time = std::chrono::high_resolution_clock::now();
        /* This function checks for collisions between darts and the robot at a rate of 1kHz as specified in initialization of the timer.
         */
        // std::string msg;
        geometry_msgs::msg::TransformStamped t;
        matrix_msgs::msg::Searchreq request;

        auto lookup_transform = [&](const std::string &target_frame, const std::string &source_frame) -> bool
        {
            try
            {
                t = tf_buffer_->lookupTransform(target_frame, source_frame, tf2::TimePoint(), 0ms);
                return true;
            }
            catch (const tf2::TransformException &ex)
            {
                // RCLCPP_INFO(this->get_logger(), "Could not transform: %s", ex.what());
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

        // Get end effector location (panda_link8)
        if (!lookup_transform("panda_link0", "panda_link7"))
            return;

        set_request_positions();

        // First Cylinder: Base link 0
        // Eigen::Vector3d link;     // xyz position of base
        // Eigen::Vector3d cyl_axis = T.block(0, 0, 3, 3).transpose() * Eigen::Vector3d(0, 1, 0); // Cylinder axis
        visualization_msgs::msg::MarkerArray list;
        // Helper to check additional cylinders
        auto check_cylinder = [&](const std::string &source_frame, double radius, double height, const double z, bool is_effector = false)
        {
            if (!lookup_transform("world", source_frame))
                return;

            Eigen::Vector3d link(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
            Eigen::Vector4d linkq(t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w);
            Eigen::Matrix3d rot;
            rot = q2R(linkq(0), linkq(1), linkq(2), linkq(3));
            Eigen::Vector3d cyl_axis = rot * Eigen::Vector3d(0, 0, 1); // why is this transposed
            Eigen::Vector3d shift = rot * Eigen::Vector3d(0, 0, z);    // why is this transposed

            link += shift;

            // publish marker
            // visualization_msgs::msg::Marker cyl;
            // cyl.header.frame_id = "world";
            // cyl.id = stoi(source_frame.substr(10));
            // cyl.header.stamp = this->get_clock()->now();
            // cyl.type = visualization_msgs::msg::Marker::CYLINDER;
            // cyl.scale.x = radius;
            // cyl.scale.y = radius;
            // cyl.scale.z = height;
            // cyl.color.r = 0.0f;
            // cyl.color.g = 1.0f;
            // cyl.color.b = 0.0f;
            // cyl.color.a = 1.0;
            // cyl.pose.position.x = link(0) + shift(0);
            // cyl.pose.position.y = link(1) + shift(1);
            // cyl.pose.position.z = link(2) + shift(2);
            // cyl.pose.orientation.x = linkq(0);
            // cyl.pose.orientation.y = linkq(1);
            // cyl.pose.orientation.z = linkq(2);
            // cyl.pose.orientation.w = linkq(3);

            // list.markers.push_back(cyl);

            // if (is_effector)
            // {
            bool any_hits = false; // Track if any dart hits the effector

            for (int g = 0; g < dartlist.length; g++)
            {
                // if (dart_check_cyl(link, cyl_axis, radius, height,
                //                    Eigen::Vector3d(dartlist.dart[g].pos.x, dartlist.dart[g].pos.y, dartlist.dart[g].pos.z),
                //                    Eigen::Vector3d(dartlist.dart[g].vel.x, dartlist.dart[g].vel.y, dartlist.dart[g].vel.z),
                //                    dartlist.dart[g].acc.z, g))

                if (check_capsule(link, cyl_axis, radius, height,
                                  Eigen::Vector3d(dartlist.dart[g].pos.x, dartlist.dart[g].pos.y, dartlist.dart[g].pos.z),
                                  Eigen::Vector3d(dartlist.dart[g].vel.x, dartlist.dart[g].vel.y, dartlist.dart[g].vel.z)))
                {
                    dartlist.dart[g].effector = is_effector; // Mark dart as hitting the effector
                    if (is_effector)
                    {
                        // RCLCPP_INFO(this->get_logger(), "End Effector Hit by dart %d!", g);
                    }
                    else
                    {
                        // RCLCPP_INFO(this->get_logger(), "%s Hit by dart %d!", source_frame.c_str(), g);
                    }

                    any_hits = true; // Record that there's at least one hit
                }
            }

            if (any_hits) // Publish only if there was at least one hit
            {
                // RCLCPP_INFO(this->get_logger(), "g is %d", g);
                request.dartlist = dartlist;
                // RCLCPP_INFO(this->get_logger(), "End Effector Hit by %s %d!", dartlist.dart[g].name.c_str(), g);
                col_pub->publish(request);
            }
            // }
            // else if (dart_check_cyl(link, cyl_axis, radius, height))
            // {
            // RCLCPP_INFO(this->get_logger(), "%s Hit!", source_frame.c_str());
            // request.dartlist = dartlist;
            // col_pub->publish(request);
            // }
        };

        remove_outdated_darts();

        // Check cylinders
        check_cylinder("panda_link1", 0.125, 0.25, -0.05); // Base Cylinder
        check_cylinder("panda_link3", 0.125, 0.3, -0.1);   // Second Cylinder
        check_cylinder("panda_link5", 0.125, 0.5, -0.1);   // Third Cylinder
        check_cylinder("panda_link4", 0.12, 0.25, 0);      // Elbow Cylinder
        check_cylinder("panda_link7", 0.1, 0.2, 0, true);  // End Effector Cylinder

        // cyl_pub->publish(list);

        // checks for first instance of a hit, from then the search node should take a snapshot of the space
        // using the dartlist in the ros msg and determine which voxels need to be avoided.

        // auto clean_dartlist = [&]()
        // {
        //     for (int i = 0; i < 5; i++)
        //     {
        //         if (dartlist.dart[i].header.stamp.sec - this->get_clock()->now().seconds() <= 3)
        //         {
        //             dartlist.dart[i].name.clear();
        //             dartlist.dart[i].pos.x = 0.0;
        //             dartlist.dart[i].pos.y = 0.0;
        //             dartlist.dart[i].pos.z = 0.0;

        //             dartlist.dart[i].vel.x = 0.0;
        //             dartlist.dart[i].vel.y = 0.0;
        //             dartlist.dart[i].vel.z = 0.0;

        //             dartlist.dart[i].acc.x = 0.0;
        //             dartlist.dart[i].acc.y = 0.0;
        //             dartlist.dart[i].acc.z = 0.0;
        //             dartlist.length--;
        //         }
        //     }
        // };

        // clean_dartlist();
        dart_pub->publish(dartlist);
        // if (dartlist.length > 0)
        // {
        // auto end_time = std::chrono::high_resolution_clock::now();
        // auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end_time - start_time);
        // RCLCPP_INFO(this->get_logger(), "Time taken by coldet: %lld microseconds", duration.count());
        // }
    }

    bool check_capsule(const Eigen::Vector3d &cb, const Eigen::Vector3d &a, const float r, const float h, const Eigen::Vector3d &o, const Eigen::Vector3d &n)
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
    // checks if dart is within robot workspace to remove markers caused by reflections off robot itself
    bool is_within_workspace(const matrix_msgs::msg::Dart &dart)
    {
        // with reference to world (mocap space origin)
        Eigen::Vector3d dartPos(dart.pos.x, dart.pos.y, dart.pos.z);
        Eigen::Vector3d tPos(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
        Eigen::Vector3d distance = dartPos - tPos;
        // RCLCPP_INFO(this->get_logger(), "t.transform.translation: (%f, %f, %f)", t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
        // RCLCPP_INFO(this->get_logger(), "dartPos: (%f, %f, %f)", dartPos(0), dartPos(1), dartPos(2));
        // RCLCPP_INFO(this->get_logger(), "Distance: (%f, %f, %f)", distance(0), distance(1), distance(2));

        // RCLCPP_INFO(this->get_logger(), "dist.z %0.3f p.z %0.3f", distance(2), dart.pos.z);
        // RCLCPP_INFO(this->get_logger(), "dist.z %0.3f p.z %0.3f", std::sqrt(distance(0) * distance(0) + distance(1) * distance(1)), std::sqrt(dart.pos.x * dart.pos.x + dart.pos.y * dart.pos.y));

        // returns true if distance is less than value in X^2 + Y^2 <= 0.6^2 (radius of cylinder) || Z
        return std::sqrt(distance(0) * distance(0) + distance(1) * distance(1)) <= 1.0 && distance(2) >= 0 && distance(2) <= 1.2;
    }
    bool is_valid_name_and_time(const matrix_msgs::msg::Dart &dart)
    {
        const rclcpp::Duration timeout(0, 250000000); // Quarter of a second threshold

        auto current_time = this->get_clock()->now();
        // if dart name is not empty AND the dart has been updated within the last 0.25 seconds,
        // the dart is valid, therefore return true
        return (!dart.name.empty() && (current_time - dart.header.stamp) <= timeout);
    }

    bool is_valid_dart_time(const matrix_msgs::msg::Dart &dart)
    {
        auto current_time = this->get_clock()->now();
        rclcpp::Duration elapsed_time = current_time - dart.header.stamp;

        // Ensure elapsed_time is non-negative
        if (elapsed_time < rclcpp::Duration(0, 0))
        {
            RCLCPP_WARN(this->get_logger(), "Dart timestamp is in the future!");
            return false;
        }

        // Ignore darts below a z value of 0.5
        if (dart.pos.z < 0.5)
        {
            // RCLCPP_WARN(this->get_logger(), "Dart is below the minimum z threshold: %.3f", dart.pos.z);
            return false;
        }

        // Check if the dart has been updated within the last 1.0 seconds
        return elapsed_time <= rclcpp::Duration(1, 0);
    }

    void print_time_since_update(const matrix_msgs::msg::Dart &dart)
    {
        auto current_time = this->get_clock()->now();
        rclcpp::Duration time_since_update = current_time - dart.header.stamp;

        // Convert duration to seconds with fractional precision
        double seconds_since_update = time_since_update.seconds();

        // RCLCPP_INFO(this->get_logger(), "Time since dart update: %.3f seconds", seconds_since_update);
    }

    void remove_outdated_darts()
    {
        int validIndex = 0;

        for (int i = 0; i < dartlist.length; ++i)
        {
            // Print how long it has been since the dart was updated
            // print_time_since_update(dartlist.dart[i]);

            // Check if the dart is valid
            if (is_valid_dart_time(dartlist.dart[i]))
            {
                // Move valid dart to the front
                if (validIndex != i)
                {
                    dartlist.dart[validIndex] = dartlist.dart[i];
                }
                validIndex++;
            }
        }

        // Clear outdated darts at the end of the list
        for (int i = validIndex; i < dartlist.length; ++i)
        {
            dartlist.dart[i] = {}; // Reset outdated darts
        }

        // Update the length of dartlist
        dartlist.length = validIndex;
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
            o << dartlist.dart[i].pos.x, dartlist.dart[i].pos.y, dartlist.dart[i].pos.z;

            // ignore dart if its moving slowly or isn't moving towards robot
            // only uses x and y for norm calculation, z doesn't really matter

            // // RCLCPP_INFO(this->get_logger(), "n is %0.5f %0.5f %0.5f, norm is %0.5f", n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
            // // RCLCPP_INFO(this->get_logger(), "norm is %0.5f", n.block(0, 0, 2, 1).norm());

            if ((n.block(0, 0, 2, 1).norm() < 0.005))
                continue;

            acc = dartlist.dart[i].acc.z;

            // // RCLCPP_INFO(this->get_logger(), "%s is %0.5f max is %0.5f", dartlist.dart[i].name.c_str(), n.norm(), max);

            // // RCLCPP_INFO(this->get_logger(), "o is %f %f %f", o(0), o(1), o(2));

            // // RCLCPP_INFO(this->get_logger(), "%s is %f %f %f", dartlist.dart[i].name.c_str(), n(0), n(1), n(2));

            b = cb - o; // b is the distance between the cylinder base and the dart

            // Cross product between n and a
            cross_na = n.cross(a);
            dot_cross = cross_na.dot(cross_na);
            dot_b_cross = b.cross(a).dot(cross_na);
            // // RCLCPP_INFO(this->get_logger(), "cross_na %0.5f %0.5f %0.5f", cross_na(0), cross_na(1), cross_na(2));
            // // RCLCPP_INFO(this->get_logger(), "dot_cross: %0.5f | a.dot(a) %0.5f | dot_b_cross %0.5f", dot_cross, a.dot(a), dot_b_cross);

            // First, since the x and y components are linear, just flatten the intersection to 2D to determine if there is a collision along an infinite length cylinder

            // Let dist1 and dist2 represent the distances at which the line intersects the cylinder
            // By calculating and checking the discriminant, we remove imaginary solutions

            // Discriminant for quadratic equation
            disc = dot_cross * r * r - a.dot(a) * pow(dot_b_cross, 2);
            // // RCLCPP_INFO(this->get_logger(), "%s disc: %f", dartlist.dart[i].name.c_str(), disc);

            if (disc < 1e-4)
            {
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

            // // Check if either intersection or the critical point is within the height bounds
            // if ((0 <= t1 && t1 <= h) || (0 <= t2 && t2 <= h) || (0 <= t_crit && t_crit <= h))
            // {
            //     return true;
            // }

            if ((0 <= t1 && t1 <= h))
            {
                // // RCLCPP_INFO(this->get_logger(), "t1: %0.5f | n: %0.5f %0.5f %0.5f | norm: %0.5f", t1, n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
                dart_check(i, t1);
                return true;
            }
            else if (0 <= t2 && t2 <= h)
            {
                // // RCLCPP_INFO(this->get_logger(), "t2: %0.5f | n: %0.5f %0.5f %0.5f | norm: %0.5f", t2, n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
                dart_check(i, t2);
                return true;
            }
            // else if ((0 <= t_crit && t_crit <= h))
            // {
            //     // RCLCPP_INFO(this->get_logger(), "tcrit=%0.5f acc=%0.5f", t_crit, acc);

            //     return true;
            // }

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
            if (disc < -1e-6)
            {
                // // RCLCPP_INFO(this->get_logger(), "disc < 0 during parabola");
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
        // // RCLCPP_INFO(this->get_logger(), "still no intersection idk");

        return false; // No intersection
    }
    bool dart_check_cyl(const Eigen::Vector3d &cb, const Eigen::Vector3d &a, const double r, const double h, const Eigen::Vector3d &o, const Eigen::Vector3d &n, const double acc, int i)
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
        // Let i be the ith dart

        Eigen::Vector3d b;
        Eigen::Vector3d cross_na;
        Eigen::Vector3d c1;
        Eigen::Vector3d c2;
        Eigen::Vector3d intersection_point;

        double dot_cross, dot_b_cross, disc, dist1, dist2, t1, t2, t_crit, A, B, C;

        // section commented out, parameters for dart passed into function (overloaded)
        // // what is o? what is n? depends on which dart it is
        // n << dartlist.dart[i].vel.x, dartlist.dart[i].vel.y, dartlist.dart[i].vel.z;
        // o << dartlist.dart[i].pos.x, dartlist.dart[i].pos.y, dartlist.dart[i].pos.z;

        // // ignore dart if its moving slowly or isn't moving towards robot
        // // only uses x and y for norm calculation, z doesn't really matter

        // // RCLCPP_INFO(this->get_logger(), "n is %0.5f %0.5f %0.5f, norm is %0.5f", n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
        // // RCLCPP_INFO(this->get_logger(), "norm is %0.5f", n.block(0, 0, 2, 1).norm());

        if ((n.block(0, 0, 3, 1).norm() < 0.005))
            return false;

        // // RCLCPP_INFO(this->get_logger(), "%s is %0.5f max is %0.5f", dartlist.dart[i].name.c_str(), n.norm(), max);

        // // RCLCPP_INFO(this->get_logger(), "o is %f %f %f", o(0), o(1), o(2));

        // // RCLCPP_INFO(this->get_logger(), "%s is %f %f %f", dartlist.dart[i].name.c_str(), n(0), n(1), n(2));

        b = cb - o; // b is the distance between the cylinder base and the dart

        // Cross product between n and a
        cross_na = n.cross(a);
        dot_cross = cross_na.dot(cross_na);
        dot_b_cross = b.cross(a).dot(cross_na);
        // // RCLCPP_INFO(this->get_logger(), "cross_na %0.5f %0.5f %0.5f", cross_na(0), cross_na(1), cross_na(2));
        // // RCLCPP_INFO(this->get_logger(), "dot_cross: %0.5f | a.dot(a) %0.5f | dot_b_cross %0.5f", dot_cross, a.dot(a), dot_b_cross);

        // First, since the x and y components are linear, just flatten the intersection to 2D to determine if there is a collision along an infinite length cylinder

        // Let dist1 and dist2 represent the distances at which the line intersects the cylinder
        // By calculating and checking the discriminant, we remove imaginary solutions

        // Discriminant for quadratic equation
        disc = dot_cross * r * r - a.dot(a) * pow(dot_b_cross, 2);
        // // RCLCPP_INFO(this->get_logger(), "%s disc: %f", dartlist.dart[i].name.c_str(), disc);

        if (disc < 1e-4)
        {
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

        // // Check if either intersection or the critical point is within the height bounds
        // if ((0 <= t1 && t1 <= h) || (0 <= t2 && t2 <= h) || (0 <= t_crit && t_crit <= h))
        // {
        //     return true;
        // }

        if ((0 <= t1 && t1 <= h))
        {
            // // RCLCPP_INFO(this->get_logger(), "t1: %0.5f | n: %0.5f %0.5f %0.5f | norm: %0.5f", t1, n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
            dart_check(i, t1);
            return true;
        }
        else if (0 <= t2 && t2 <= h)
        {
            // // RCLCPP_INFO(this->get_logger(), "t2: %0.5f | n: %0.5f %0.5f %0.5f | norm: %0.5f", t2, n(0), n(1), n(2), n.block(0, 0, 2, 1).norm());
            dart_check(i, t2);
            return true;
        }
        // else if ((0 <= t_crit && t_crit <= h))
        // {
        //     // RCLCPP_INFO(this->get_logger(), "tcrit=%0.5f acc=%0.5f", t_crit, acc);

        //     return true;
        // }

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
        if (disc < -1e-6)
        {
            // // RCLCPP_INFO(this->get_logger(), "disc < 0 during parabola");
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

        // // RCLCPP_INFO(this->get_logger(), "still no intersection idk");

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
        // // RCLCPP_INFO(this->get_logger(), "%f %f %f", x, y, z);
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
    void dart_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        // Listens to stream from ViconSystem and adds it to the dartlist buffer

        // Regex to match "dart" followed by digits
        const std::regex reg("dart_\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            for (int i = 0; i < 5; i++)
            { // if this dart exists in the list, update it
                // // RCLCPP_INFO(this->get_logger(), "dartlist dart name %s msg name %s", dartlist.dart[i].name.c_str(), msg.name.c_str());

                // if (sqrt(msg.x * msg.x + msg.y + msg.y) > 2)
                //     continue;

                if (dartlist.dart[i].name == msg.name)
                {
                    // // RCLCPP_INFO(this->get_logger(), "found");
                    dartlist.dart[i].header.stamp = this->get_clock()->now();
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
                    // // RCLCPP_INFO(this->get_logger(), "empty");

                    dartlist.dart[i].name = msg.name;
                    dartlist.dart[i].header.stamp = this->get_clock()->now();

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
        }

        // RCLCPP_INFO(this->get_logger(), "Dartlist length %d", dartlist.length);
    }

    std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<matrix_msgs::msg::Searchreq>::SharedPtr col_pub;
    rclcpp::Publisher<matrix_msgs::msg::Dartlist>::SharedPtr dart_pub;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cyl_pub;

    double max = 0;
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr subscription_;
    matrix_msgs::msg::Dartlist dartlist;
    Eigen::Matrix4d T;
    bool timer_active_ = false;
    // Eigen::Vector3d dartPos, dartDir;
    Eigen::Vector4d Tq;
    geometry_msgs::msg::TransformStamped t;
    // std::array<darts_t, 10> darts;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DartDetection>());
    rclcpp::shutdown();
    return 0;
}