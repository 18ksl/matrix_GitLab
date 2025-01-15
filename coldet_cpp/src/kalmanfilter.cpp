#include <memory>
#include <regex>
#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "ros2_vicon_cpp/msg/objectros.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "matrix_msgs/msg/dartlist.hpp"

using namespace std::chrono_literals;

using std::placeholders::_1;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector3d = Eigen::Matrix<double, 3, 1>;
typedef struct
{
    std::string name;
    Vector7d x;
    Matrix7d P;
    Vector3d z;

} kf_msg_t;
class KalmanFilter : public rclcpp::Node
{
public:
    KalmanFilter()
        : Node("kalman_filter")
    {
        subscription_ = this->create_subscription<ros2_vicon_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&KalmanFilter::topic_callback, this, std::placeholders::_1));

        marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("Kalman_Filter", 1);

        dart_pub = this->create_publisher<matrix_msgs::msg::Dartlist>("Darts", 1);

        // initial conditions for all objects
        F << 1, T, 0, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0, 0,
            0, 0, 1, T, 0, 0, 0,
            0, 0, 0, 1, 0, 0, 0,
            0, 0, 0, 0, 1, T, 0.5 * T * T,
            0, 0, 0, 0, 0, 1, T,
            0, 0, 0, 0, 0, 0, 1;

        Q << T * T * T * T / 4, T * T * T / 2, 0, 0, 0, 0, 0,
            T * T * T / 2, T * T, 0, 0, 0, 0, 0,
            0, 0, T * T * T * T / 4, T * T * T / 2, 0, 0, 0,
            0, 0, T * T * T / 2, T * T, 0, 0, 0,
            0, 0, 0, 0, T * T * T * T / 4, T * T * T / 2, T * T / 2,
            0, 0, 0, 0, T * T * T / 2, T * T, T,
            0, 0, 0, 0, T * T / 2, T, 1;
        Q = Q * 0.1; // random acceleration variance of the model

        R << 0.001 * 0.001, 0, 0,
            0, 0.001 * 0.001, 0,
            0, 0, 0.001 * 0.001;

        // setup for specific objects
        // double E = 700;
        // P << E, 0, 0, 0, 0, 0, 0,
        //     0, E, 0, 0, 0, 0, 0,
        //     0, 0, E, 0, 0, 0, 0,
        //     0, 0, 0, E, 0, 0, 0,
        //     0, 0, 0, 0, E, 0, 0,
        //     0, 0, 0, 0, 0, E, 0,
        //     0, 0, 0, 0, 0, 0, E;

        // x = z;
    }

private:
    void topic_callback(const ros2_vicon_cpp::msg::Objectros &msg)
    {
        // Regex to match "dart" followed by digits
        const std::regex reg("dart_\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            
            for (auto &dart : darts)
            {
                // Check if the dart is already present
                // RCLCPP_INFO(this->get_logger(), "Check if the dart is already present");
                // RCLCPP_INFO(this->get_logger(), "dart name: %s | msg name: %s", dart.name.c_str(), msg.name.c_str());

                if (dart.name == msg.name)
                {
                    // dart_found = true;
                    // RCLCPP_INFO(this->get_logger(), "Dart found");

                    dart.z << msg.x, msg.y, msg.z; // Update the Z vector
                    // RCLCPP_INFO(this->get_logger(), "Dart %s measurement %f %f %f", dart.name.c_str(), msg.x, msg.y, msg.z);

                    break; // Exit early as we've found the dart
                }
                // If the dart name is empty, it's an unused slot, and we can add a new dart
                else if (dart.name.empty())
                {
                    // RCLCPP_INFO(this->get_logger(), "Slot empty");
                    num_darts++;
                    // dart_found = true;
                    dart.name = msg.name;
                    dart.x = initial_x; // Use preinitialized values
                    dart.P = initial_P;
                    dart.z << msg.x, msg.y, msg.z; // Set Z vector
                    break;                         // Exit early as we've added a new dart
                }
            }
            // Check if the timer is set, don't want it running if there are no darts yet
            if (!timer_active_)
            {
                RCLCPP_INFO(this->get_logger(), "Start Timer");

                timer_ = this->create_wall_timer(
                    10ms, std::bind(&KalmanFilter::timer_callback, this));
                timer_active_ = true;
            }
        }
    }
    void timer_callback()
    {
        matrix_msgs::msg::Dartlist dartlist;
        // RCLCPP_INFO(this->get_logger(), "Timer Loop");

        for (int i = 0; i < num_darts; i++)
        {
            // Perform kalmanfilter update on dart
            // RCLCPP_INFO(this->get_logger(), "Update Kalman Filter");

            kalmanfilter(&darts[i]);
            // RCLCPP_INFO(this->get_logger(), "Dart %s measurement %f %f %f", darts[i].name.c_str(), darts[i].z(0), darts[i].z(1), darts[i].z(2));

            // update marker position in rviz
            // RCLCPP_INFO(this->get_logger(), "Update Marker");
            markerUpdate(&darts[i]);

            // add dart to list of darts to be published
            dartlist.dart[i].name = darts[i].name;
            dartlist.dart[i].pos.x = darts[i].x(0);
            dartlist.dart[i].pos.y = darts[i].x(2);
            dartlist.dart[i].pos.z = darts[i].x(4);
            dartlist.dart[i].vel.x = darts[i].x(1);
            dartlist.dart[i].vel.y = darts[i].x(3);
            dartlist.dart[i].vel.z = darts[i].x(5);
            dartlist.dart[i].acc = darts[i].x(6);

            RCLCPP_INFO(this->get_logger(), "Dart %s measurement %f %f %f", darts[i].name.c_str(), darts[i].x(1), darts[i].x(3), darts[i].x(5));

            // RCLCPP_INFO(this->get_logger(), "Publish Dartlist");
        }
        dartlist.length = num_darts;
        dart_pub->publish(dartlist);
    }
    void kalmanfilter(kf_msg_t *dart)
    {
        // Predict
        x_next = F * dart->x;
        P_next = F * dart->P * F.transpose() + Q;

        // RCLCPP_INFO(this->get_logger(), "Dart %s measurement %f %f %f", dart->name.c_str(), dart->z(0), dart->z(1), dart->z(2));

        // Update
        H << 1, 0, 0, 0, 0, 0, 0,
            0, 0, 1, 0, 0, 0, 0,
            0, 0, 0, 0, 1, 0, 0;
        HT = H.transpose();
        K = P_next * HT * (H * P_next * HT + R).inverse();

        dart->x = x_next + K * (dart->z - H * x_next);
        Matrix7d Temp = (Eigen::MatrixXd::Identity(7, 7) - K * H);
        dart->P = (Temp)*P_next * Temp.transpose() + K * R * K.transpose();
        // RCLCPP_INFO(this->get_logger(), "Update Kalman Filter");
    }
    void markerUpdate(kf_msg_t *dart)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "world";
        marker.action = visualization_msgs::msg::Marker::DELETEALL;
        marker_pub->publish(marker);

        marker.id = stoi(dart->name.substr(5));
        marker.header.stamp = this->get_clock()->now();
        marker.action = 0;
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.scale.z = 0.1;
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;

        marker.pose.position.x = dart->x(0);
        marker.pose.position.y = dart->x(2);
        marker.pose.position.z = dart->x(4);
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;
        marker_pub->publish(marker);
        // RCLCPP_INFO(this->get_logger(), "Publish Marker");
    }
    // void load(Matrix7D &mat, _Float64[49] arr) // loads a 1D array into a 2D eigen matrix
    // {
    //     for (int i = 0; i < 7; i++)
    //     {
    //         for (int j = 0; j < 7; j++)
    //         {
    //             mat(i, j) = arr[i * 7 + j];
    //         }
    //     }
    // }

    // void store(Matrix7D &mat, _Float64[49] arr) // stores a 2D eigen matrix as a 1D array
    // {
    //     for (int i = 0; i < 7; i++)
    //     {
    //         for (int j = 0; j < 7; j++)
    //         {
    //             arr[i * 7 + j] = mat(i, j);
    //         }
    //     }
    // }

    Vector7d x_next;
    Matrix7d F;
    Matrix7d P_next;
    Matrix7d Q;
    Eigen::Matrix<double, 7, 3> K;
    Eigen::Matrix<double, 7, 3> HT;
    Eigen::Matrix<double, 3, 7> H;
    Eigen::Matrix3d R;
    double T = 0.01;
    std::array<kf_msg_t, 10> darts;
    int num_darts = 0;
    // std::array<visualization_msgs::msg::Marker, 10> markers;
    rclcpp::Subscription<ros2_vicon_cpp::msg::Objectros>::SharedPtr subscription_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;
    rclcpp::Publisher<matrix_msgs::msg::Dartlist>::SharedPtr dart_pub;
    bool timer_active_ = false;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KalmanFilter>());
    rclcpp::shutdown();
    return 0;
}
