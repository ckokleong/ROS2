#ifndef STUDICA_CONTROL__DRIVETRAIN_COMPONENT_HPP_
#define STUDICA_CONTROL__DRIVETRAIN_COMPONENT_HPP_

#include <array>
#include <chrono>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "studica_control/omni_inverse_kinematics.hpp"
#include "studica_control/four_wheel_inverse_kinematics.hpp"
#include "studica_control/msg/encoder_distance_stamped.hpp"
#include "studica_control/wheel_pid.hpp"

namespace studica_control {

class Drivetrain : public rclcpp::Node {
public:
    static std::shared_ptr<rclcpp::Node> initialize(rclcpp::Node *control);
    explicit Drivetrain(rclcpp::Node *control);

private:
    void on_command(const geometry_msgs::msg::Twist::SharedPtr msg);
    void on_encoder(size_t wheel, const studica_control::msg::EncoderDistanceStamped::SharedPtr msg);
    void publish_commands();

    OmniGeometry geometry_;
    FourWheelGeometry four_geometry_;
    size_t wheel_count_{3};
    std::array<double, 4> directions_{};
    std::chrono::steady_clock::time_point last_command_{};
    std::chrono::duration<double> timeout_;
    std::array<double, 4> duties_{};
    bool pid_enabled_{false};
    double feedback_timeout_{};
    double max_feedback_speed_{};
    std::array<double, 4> encoder_directions_{};
    std::array<double, 4> measured_speed_{};
    std::array<studica_control::msg::EncoderDistanceStamped::SharedPtr, 4> previous_encoders_{};
    std::array<std::chrono::steady_clock::time_point, 4> feedback_received_{};
    std::chrono::steady_clock::time_point last_pid_update_{};
    std::vector<WheelPid> pids_;
    std::array<rclcpp::Subscription<studica_control::msg::EncoderDistanceStamped>::SharedPtr, 4>
        encoder_subscriptions_;
    std::array<rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr, 4> publishers_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace studica_control

#endif  // STUDICA_CONTROL__DRIVETRAIN_COMPONENT_HPP_
