#ifndef STUDICA_CONTROL__WHEEL_ODOMETRY_COMPONENT_HPP_
#define STUDICA_CONTROL__WHEEL_ODOMETRY_COMPONENT_HPP_

#include <array>
#include <memory>

#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "studica_control/msg/encoder_distance_stamped.hpp"
#include "studica_control/four_wheel_forward_kinematics.hpp"

namespace studica_control {

class WheelOdometry : public rclcpp::Node {
public:
    static std::shared_ptr<rclcpp::Node> initialize(rclcpp::Node *control);
    explicit WheelOdometry(rclcpp::Node *control);

private:
    using Encoder = studica_control::msg::EncoderDistanceStamped;
    void on_encoder(size_t wheel, Encoder::SharedPtr msg);
    std::array<double, 3> angles_{};
    std::array<double, 4> directions_{};
    FourWheelGeometry four_geometry_;
    size_t wheel_count_{3};
    double distance_{};
    double max_skew_{};
    double max_interval_{};
    double max_speed_{};
    std::array<double, 3> variances_{};
    std::string base_frame_;
    std::array<Encoder::SharedPtr, 4> pending_{};
    std::array<Encoder::SharedPtr, 4> previous_{};
    std::array<rclcpp::Subscription<Encoder>::SharedPtr, 4> subscriptions_;
    rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr publisher_;
};

}  // namespace studica_control

#endif  // STUDICA_CONTROL__WHEEL_ODOMETRY_COMPONENT_HPP_
