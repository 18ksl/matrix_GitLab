#include <memory>

#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "messages_cpp/msg/objectros.hpp"

using std::placeholders::_1;

class KalmanFilter : public rclcpp::Node
{
public:
    using Matrix7D = Eigen::Matrix<double, 7, 7>;

    KalmanFilter()
        : Node("kalman_filter")
    {
        subscription_ = this->create_subscription<messages_cpp::msg::Objectros>(
            "ViconSystem", 1, std::bind(&CollisionDetection::topic_callback, this, std::placeholders::_1));

        timer_ = this->create_wall_timer(
            10ms, std::bind(&KalmanFilter::timer_callback, this));
        F << 1, T, 0, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0, 0,
            0, 0, 1, T, 0, 0, 0,
            0, 0, 0, 1, 0, 0, 0,
            0, 0, 0, 0, 1, T, 0.5 * T * T,
            0, 0, 0, 0, 0, 1, T,
            0, 0, 0, 0, 0, 0, 1;
        double E = 700;
        P << E, 0, 0, 0, 0, 0, 0,
            0, E, 0, 0, 0, 0, 0,
            0, 0, E, 0, 0, 0, 0,
            0, 0, 0, E, 0, 0, 0,
            0, 0, 0, 0, E, 0, 0,
            0, 0, 0, 0, 0, E, 0,
            0, 0, 0, 0, 0, 0, E;
        Q << T * T * T * T / 4, T * T * T / 2, 0, 0, 0, 0, 0,
            T * T * T / 2, T * T, 0, 0, 0, 0, 0,
            0, 0, T * T * T * T / 4, T * T * T / 2, 0, 0, 0,
            0, 0, T * T * T / 2, T * T, 0, 0, 0 0, 0, 0, 0,
            T * T * T * T / 4, T * T * T / 2, T * T / 2,
            0, 0, 0, 0, T * T * T / 2, T * T, T,
            0, 0, 0, 0, T * T / 2, T, 1;
        Q = Q * 0.1; // random acceleration variance of the model
        x = z;
    }

private:
    void topic_callback(const messages_cpp::msg::Objectros &msg)
    {
        z << msg.x, 0, msg.y, 0, msg.z, 0, 0;
    }
    void timer_callback()
    {
        // Predict
        x_next = F * x;
        P_next = F * P * F.transpose() + Q;

        // Update
        HT = H.transpose();
        K = P_next * HT(H * P_next * HT + R).inverse();

        x = x_next + K(z - H * x_next);
        Matrix7D Temp = (Matrix7AD::Identity() - K * H);
        P = (Temp)*P_next * (Temp.transpose()) + K * R * K.transpose();
    }
    Matrix7D x_next;
    Matrix7D F;
    Matrix7D P;
    Matrix7D P_next;
    Matrix7D Q;
    Matrix7D HT;
    Eigen::Matrix<double, 3, 7> H;
    Eigen::Matrix3D R;
    Eigen::Matrix<double, 7, 1> z;
    double T = 0.01;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KalmanFilter>());
    rclcpp::shutdown();
    return 0;
}