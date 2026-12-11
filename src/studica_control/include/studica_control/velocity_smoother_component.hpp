#ifndef STUDICA_CONTROL__VELOCITY_SMOOTHER_COMPONENT_HPP_
#define STUDICA_CONTROL__VELOCITY_SMOOTHER_COMPONENT_HPP_

#include <array>
#include <chrono>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"

namespace studica_control {

class VelocitySmoother : public rclcpp::Node {
public:
    static std::shared_ptr<rclcpp::Node> initialize(rclcpp::Node *control);
    explicit VelocitySmoother(rclcpp::Node *control);

private:
    void on_command(const geometry_msgs::msg::Twist::SharedPtr msg);
    void publish_command();
    std::array<double, 3> acceleration_{}, limit_{}, target_{}, current_{};
    std::chrono::steady_clock::time_point last_input_{}, last_update_{};
    std::chrono::duration<double> timeout_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace studica_control
#endif
