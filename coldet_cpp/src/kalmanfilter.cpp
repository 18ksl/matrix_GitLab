#include <memory>
#include <regex>
#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "messages_cpp/msg/objectros.hpp"
#include "visualization_msgs/msg/marker.hpp"

#define FREE(arr)    \
    if (arr != NULL) \
    {                \
        free(arr);   \
        arr = NULL;  \
    }
using namespace std::chrono_literals;

using std::placeholders::_1;
using Matrix7D = Eigen::Matrix<double, 7, 7>;
using Vector7D = Eigen::Matrix<double, 7, 1>;
typedef struct
{
    std::string name;
    Vector7D x;
    Matrix7D P;
    Eigen::Matrix<double, 3, 1> z;

} kf_msg_t;
class KalmanFilter : public rclcpp::Node
{
public:
    KalmanFilter()
        : Node("kalman_filter")
    {
        subscription_ = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&KalmanFilter::topic_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            10ms, std::bind(&KalmanFilter::timer_callback, this));

        marker_pub = this->create_publisher<visualization_msgs::msg::Marker>("Kalman_Filter", 1);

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
    void topic_callback(const messages_cpp::msg::Objectros &msg)
    {
        // Regex to match "dart" followed by digits
        const std::regex reg("dart\\d+");

        // Check if the incoming message is a dart
        if (std::regex_search(msg.name, reg))
        {
            // bool dart_found = false;

            // Prepare the common initialization values once
            Vector7D initial_x;
            initial_x << msg.x, 0, msg.y, 0, msg.z, 0, 0;

            Matrix7D initial_P;
            double E = 700;
            initial_P << E, 0, 0, 0, 0, 0, 0,
                0, E, 0, 0, 0, 0, 0,
                0, 0, E, 0, 0, 0, 0,
                0, 0, 0, E, 0, 0, 0,
                0, 0, 0, 0, E, 0, 0,
                0, 0, 0, 0, 0, E, 0,
                0, 0, 0, 0, 0, 0, E;

            for (auto &dart : darts)
            {
                // Check if the dart is already present
                if (dart.name == msg.name)
                {
                    // dart_found = true;
                    dart.z << msg.x, msg.y, msg.z; // Update the Z vector
                    break;                         // Exit early as we've found the dart
                }
                // If the dart name is empty, it's an unused slot, and we can add a new dart
                else if (dart.name.empty())
                {
                    // dart_found = true;
                    dart.name = msg.name;
                    dart.x = initial_x; // Use preinitialized values
                    dart.P = initial_P;
                    dart.z << msg.x, msg.y, msg.z; // Set Z vector
                    break;                         // Exit early as we've added a new dart
                }
            }
        }
    }
    void timer_callback()
    {
        for (auto &dart : darts)
        {
            kalmanfilter(&dart);
            markerUpdate(&dart);
        }
    }
    void kalmanfilter(kf_msg_t *dart)
    {
        // Predict
        x_next = F * dart->x;
        P_next = F * dart->P * F.transpose() + Q;

        // Update
        H << dart->z(0), 0, 0, 0, 0, 0, 0,
            0, 0, dart->z(1), 0, 0, 0, 0,
            0, 0, 0, 0, dart->z(2), 0, 0;
        HT = H.transpose();
        K = P_next * HT * (H * P_next * HT + R).inverse();

        dart->x = x_next + K * (dart->z - H * x_next);
        Matrix7D Temp = (Eigen::MatrixXd::Identity(7, 7) - K * H);
        dart->P = (Temp)*P_next * Temp.transpose() + K * R * K.transpose();
    }
    void markerUpdate(kf_msg_t *dart)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = dart->name;
        marker.id = stoi(dart->name.substr(4));
        marker.header.stamp = this->get_clock()->now();
        marker.type = visualization_msgs::msg::Marker::CUBE;
        marker.scale.x = 0.1;
        marker.scale.y = 0.1;
        marker.scale.z = 0.1;
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0;

        marker.pose.position.x = dart->x(0);
        marker.pose.position.y = dart->x(1);
        marker.pose.position.z = dart->x(2);
        marker.pose.orientation.x = 0;
        marker.pose.orientation.y = 0;
        marker.pose.orientation.z = 0;
        marker.pose.orientation.w = 1;
        marker_pub->publish(marker);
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

    Vector7D x_next;
    Matrix7D F;
    Matrix7D P_next;
    Matrix7D Q;
    Eigen::Matrix<double, 7, 3> K;
    Eigen::Matrix<double, 7, 3> HT;
    Eigen::Matrix<double, 3, 7> H;
    Eigen::Matrix3d R;
    double T = 0.01;
    std::array<kf_msg_t, 10> darts;
    std::array<visualization_msgs::msg::Marker, 10> markers;
    rclcpp::Subscription<messages_cpp::msg::Objectros>::SharedPtr subscription_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KalmanFilter>());
    rclcpp::shutdown();
    return 0;
}
