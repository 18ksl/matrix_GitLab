#include "vicontransformpub_cpp/blasterpub.hpp"

BlasterPublisher::BlasterPublisher()
    : Node("blasterpublisher")
{
    // Initialize the transform broadcaster
    tf_broadcaster_ =
        std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    subscription_ = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
        "/ViconSystem", 1,
        std::bind(&BlasterPublisher::handle_pose, this, std::placeholders::_1));
    array_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("blaster_line", 1);

    // transform_sub = this->create_subscription<geometry_msgs::msg::TransformStamped>(
    //     "ViconTransform", 10, std::bind(&BlasterPublisher::tf_callback, this, std::placeholders::_1));
    // tf_buffer_ =
    //     std::make_unique<tf2_ros::Buffer>(this->get_clock());
    // tf_listener_ =
    //     std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    // target_frame_ = this->declare_parameter<std::string>("target_frame", "panda_link7");

    // std::string fromFrameRel = target_frame_.c_str();
    // std::string toFrameRel = "panda_link0";
    // geometry_msgs::msg::TransformStamped t_ER;
    // using namespace std::chrono_literals;
    // std::string msg;
    // while (!tf_buffer_->canTransform(toFrameRel, fromFrameRel, tf2::TimePointZero, 0ms, &msg) && rclcpp::ok())
    // {
    // }
    // try
    // {
    //     t_ER = tf_buffer_->lookupTransform(
    //         toFrameRel, fromFrameRel,
    //         tf2::TimePointZero);
    // }
    // catch (const tf2::TransformException &ex)
    // {
    //     RCLCPP_INFO(
    //         this->get_logger(), "Could not transform %s to %s: %s",
    //         toFrameRel.c_str(), fromFrameRel.c_str(), ex.what());
    // }
    // Eigen::Vector3f p_ER;
    // p_ER << t_ER.transform.translation.x, t_ER.transform.translation.y, t_ER.transform.translation.z;
    // Eigen::Matrix3f R_ER = q2R(t_ER.transform.rotation.w, t_ER.transform.rotation.x, t_ER.transform.rotation.y, t_ER.transform.rotation.z);
    // Eigen::Matrix4f T70;
    // T_ER.block(0, 0, 3, 3) = R_ER;
    // T_ER.block(0, 3, 3, 1) = p_ER;
    // RCLCPP_INFO(this->get_logger(), "done");
}
// TODO: MAKE A Broadcaster that broadcasts
void BlasterPublisher::handle_pose(const ros2_vicon_cpp::msg::Objectros &msg)
{

    geometry_msgs::msg::TransformStamped t;

    if (msg.name == "blaster")
    {

        // Take blaster data and transform it to rviz (robot)
        // Eigen::Vector3f p;
        // p << msg.x, msg.y, msg.z;
        // Eigen::Matrix3f R;
        // R = q2R(msg.qw, msg.qx, msg.qy, msg.qz);

        // RCLCPP_INFO(this->get_logger(), "%.2f %.2f %.2f", msg.x, msg.y, msg.z);
        // RCLCPP_INFO(this->get_logger(), "%.2f %.2f %.2f %.2f", msg.qx, msg.qy, msg.qz, msg.qw);

        // Eigen::Matrix4f T_MB, T_RB, T_EM, T_RE;
        // Need T from Robot to Blaster T_RB
        // Have T_ME, T_ER, T_MB
        // T_RB=T_RE*T_EM*T_MB
        // Invert T_ER and T_ME

        // T_MB.block(0, 0, 3, 3) = R;
        // T_MB.block(0, 3, 3, 1) = p;
        // T_MB.block(3, 0, 1, 4) << 0, 0, 0, 1;

        // T_EM.block(0, 0, 3, 3) = T_ME.block(0, 0, 3, 3).transpose(); // transpose rotation matrix
        // R = T_EM.block(0, 0, 3, 3);                                  // R is now transpose
        // T_EM.block(0, 3, 3, 1) = -1 * T_EM.block(0, 3, 3, 1);        // invert translation vector
        // T_EM.block(0, 3, 3, 1) = R * T_ME.block(0, 3, 3, 1);         // multiply transpose rotation by translation vector
        // T_EM.block(3, 0, 1, 4) << 0, 0, 0, 1;

        // T_RE.block(0, 0, 3, 3) = T_ER.block(0, 0, 3, 3).transpose();
        // R = T_RE.block(0, 0, 3, 3);
        // T_RE.block(0, 3, 3, 1) = -1 * T_RE.block(0, 3, 3, 1);
        // T_RE.block(0, 3, 3, 1) = R * T_ER.block(0, 3, 3, 1);
        // T_RE.block(3, 0, 1, 4) << 0, 0, 0, 1;

        // T_RB = T_RE * T_EM * T_MB;

        // R = T_RB.block(0, 0, 3, 3);
        // p = T_RB.block(0, 3, 3, 1);
        // Eigen::Vector4f q = R2q(R);

        // Read message content and assign it to
        // corresponding tf variables
        t.header.stamp = this->get_clock()->now();
        t.header.frame_id = "world";
        t.child_frame_id = "blaster";

        //
        t.transform.translation.x = msg.x;
        t.transform.translation.y = msg.y;
        t.transform.translation.z = msg.z;
        t.transform.rotation.x = msg.qx;
        t.transform.rotation.y = msg.qy;
        t.transform.rotation.z = msg.qz;
        t.transform.rotation.w = msg.qw;

        // Send the transformation
        // RCLCPP_INFO(this->get_logger(), "%.2f %.2f %.2f", p(0), p(1), p(2));
        // RCLCPP_INFO(this->get_logger(), "%.2f %.2f %.2f %.2f", q(0), q(1), q(2), q(3));

        tf_broadcaster_->sendTransform(t);

        // Create Line Marker
        visualization_msgs::msg::MarkerArray array;
        visualization_msgs::msg::Marker line;
        visualization_msgs::msg::Marker cube;
        geometry_msgs::msg::Point p1, p2;

        line.header.frame_id = "blaster";
        line.id = 1;
        // line.header.stamp = this->get_clock()->now();
        line.type = visualization_msgs::msg::Marker::LINE_LIST;
        line.scale.x = 0.01;
        line.scale.y = 0.01;
        line.scale.z = 0.01;
        line.color.r = 0.0f;
        line.color.g = 1.0f;
        line.color.b = 1.0f;
        line.color.a = 1.0;
        line.pose.orientation.x = 0;
        line.pose.orientation.y = 0;
        line.pose.orientation.z = 0; //.7071068;
        line.pose.orientation.w = 1; //.7071068;
        // line.points.clear(); // Clear points for each new marker

        p1.x = 0;
        p1.y = 0;
        p1.z = 0;

        Eigen::Matrix3f dir = q2R(msg.qw, msg.qx, msg.qy, msg.qz);
        Eigen::Vector3f y_dir = dir.block(0, 0, 3, 1);

        // Second point of the line
        p2.x = 0;
        p2.y = 100;
        p2.z = 0;

        line.points.push_back(p1);
        line.points.push_back(p2);
        array.markers.push_back(line);

        array_pub->publish(array);
    }
}
void BlasterPublisher::tf_callback(const geometry_msgs::msg::TransformStamped &msg)
{
    // Get the registration transform and store in T_ME
    float x = msg.transform.rotation.x;
    float y = msg.transform.rotation.y;
    float z = msg.transform.rotation.z;
    float w = msg.transform.rotation.w;
    Eigen::Matrix3f R = q2R(w, x, y, z);

    x = msg.transform.translation.x;
    y = msg.transform.translation.y;
    z = msg.transform.translation.z;
    Eigen::Vector3f p;
    p << x, y, z;
    T_ME.block(0, 0, 3, 3) = R;
    T_ME.block(0, 3, 3, 1) = p;
    T_ME.block(3, 0, 1, 4) << 0, 0, 0, 1;
}
const Eigen::Matrix3f BlasterPublisher::q2R(float w, float x, float y, float z)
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
const Eigen::Vector4f BlasterPublisher::R2q(const Eigen::Matrix3f &R)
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
// void voxel_calc(const float pos, const Eigen::Vector4f &q)
// {
//     // http://www.cse.yorku.ca/~amana/research/grid.pdf
//     // initialization
//     float xMax, xMin float *yMax, yMin, zMax, zMin;
//     xMax = 7;
//     xMin = -7;
//     *yMax = &xMax;
//     *zMax = &xMax;
//     *yMin = &xMin;
//     *zMin = &xMin;

//     switch()

//     // Extend blaster position infinitely

//     //

//     // Add to grid
// }
