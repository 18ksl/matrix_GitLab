#include <memory>

#include "rclcpp/rclcpp.hpp"
#include <Eigen/Eigen>
#include "coldet_cpp/srv/kalmanfilter.hpp"
using std::placeholders::_1;

using Matrix7D = Eigen::Matrix<double, 7, 7>;
using Vector7D = Eigen::Matrix<double, 7, 1>;
void kalman_filter(const std::shared_ptr<coldet_cpp::srv::Kalmanfilter::Request> request,
                   std::shared_ptr<coldet_cpp::srv::Kalmanfilter::Response> response)
{
    Eigen::Map<Vector7D> x(request.x.data());
    Eigen::Map<Matrix7D> P(request.P.data());
    Eigen::Map<Vector7D> z(request.z.data());
    Matrix7D F;
    Matrix7D P_next;
    Matrix7D Q;
    Matrix7D HT;
    Eigen::Matrix<double, 3, 7> H;
    Eigen::Matrix3D R;
    double T = 0.01;
    double E = 700;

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
        0, 0, T * T * T / 2, T * T, 0, 0, 0 0, 0, 0, 0,
        T * T * T * T / 4, T * T * T / 2, T * T / 2,
        0, 0, 0, 0, T * T * T / 2, T * T, T,
        0, 0, 0, 0, T * T / 2, T, 1;
    Q = Q * 0.1; // random acceleration variance of the model

    R << 0.001 * 0.001, 0, 0,
        0, 0.001 * 0.001, 0,
        0, 0, 0.001 * 0.001;

    x = F * x;
    P = F * P * F.transpose() + Q;

    // Update
    HT = H.transpose();
    K = P_next * HT(H * P_next * HT + R).inverse();

    x = x_next + K(z - H * x_next);
    Matrix7D Temp = (Matrix7D::Identity() - K * H);
    P = (Temp)*P_next * (Temp.transpose()) + K * R * K.transpose();

    // Assign new values to response
    Eigen::Map<Vector7D>(response.x.data()) = x;
    Eigen::Map<Matrix7D>(response.P.data()) = P;
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    std::shared_ptr<rclcpp::Node> node = rclcpp::Node::make_shared("kalman_filter_server");

    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr service =
        node->create_service<example_interfaces::srv::AddTwoInts>("kalman_filter", &kalman_filter);

    RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Kalman filter loaded.");

    rclcpp::spin(node);
    rclcpp::shutdown();
}