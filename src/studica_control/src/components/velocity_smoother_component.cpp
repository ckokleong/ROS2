#include "studica_control/velocity_smoother_component.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace studica_control {

std::shared_ptr<rclcpp::Node> VelocitySmoother::initialize(rclcpp::Node *control) {
    return std::make_shared<VelocitySmoother>(control);
}

VelocitySmoother::VelocitySmoother(rclcpp::Node *control) : Node("studica_velocity_smoother") {
    const auto input = control->declare_parameter<std::string>("velocity_smoother.input_topic", "cmd_vel_raw");
    const auto output = control->declare_parameter<std::string>("velocity_smoother.output_topic", "cmd_vel");
    const auto limits = control->declare_parameter<std::vector<double>>(
        "velocity_smoother.max_velocity", std::vector<double>{});
    const auto acceleration = control->declare_parameter<std::vector<double>>(
        "velocity_smoother.max_acceleration", std::vector<double>{});
    const double timeout = control->declare_parameter<double>("velocity_smoother.input_timeout_sec", 0.3);
    const int rate = control->declare_parameter<int>("velocity_smoother.publish_rate_hz", 50);
    if (input.empty() || output.empty() || limits.size() != 3 ||
        acceleration.size() != 3 || !std::isfinite(timeout) || timeout <= 0 || rate < 1 || rate > 1000)
        throw std::invalid_argument("invalid velocity smoother configuration");
    if (get_node_topics_interface()->resolve_topic_name(input) ==
        get_node_topics_interface()->resolve_topic_name(output))
        throw std::invalid_argument("velocity smoother input and output resolve to the same topic");
    for (size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(limits[i]) || limits[i] < 0 ||
            !std::isfinite(acceleration[i]) || acceleration[i] <= 0)
            throw std::invalid_argument("invalid velocity smoother limits");
        limit_[i] = limits[i];
        acceleration_[i] = acceleration[i];
    }
    timeout_ = std::chrono::duration<double>(timeout);
    publisher_ = create_publisher<geometry_msgs::msg::Twist>(output, 1);
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        input, 1, std::bind(&VelocitySmoother::on_command, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::milliseconds(1000 / rate),
        std::bind(&VelocitySmoother::publish_command, this));
}

void VelocitySmoother::on_command(const geometry_msgs::msg::Twist::SharedPtr msg) {
    const std::array<double, 3> command{msg->linear.x, msg->linear.y, msg->angular.z};
    if (!std::all_of(command.begin(), command.end(), [](double value) { return std::isfinite(value); })) {
        target_.fill(0.0);
        current_.fill(0.0);
        last_input_ = {};
        RCLCPP_ERROR(get_logger(), "invalid velocity command; stopping smoother");
        return;
    }
    for (size_t i = 0; i < 3; ++i) target_[i] = std::clamp(command[i], -limit_[i], limit_[i]);
    last_input_ = std::chrono::steady_clock::now();
    if (target_[0] == 0.0 && target_[1] == 0.0 && target_[2] == 0.0) current_.fill(0.0);
}

void VelocitySmoother::publish_command() {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - last_update_).count();
    if (last_input_ != std::chrono::steady_clock::time_point{} && now - last_input_ > timeout_ &&
        std::any_of(current_.begin(), current_.end(), [](double value) { return value != 0.0; })) {
        RCLCPP_WARN(get_logger(), "velocity input timed out; stopping smoother");
    }
    if (last_input_ == std::chrono::steady_clock::time_point{} || now - last_input_ > timeout_ ||
        last_update_ == std::chrono::steady_clock::time_point{} || dt <= 0 || dt > timeout_.count()) {
        current_.fill(0.0);
    } else {
        for (size_t i = 0; i < 3; ++i)
            current_[i] += std::clamp(target_[i] - current_[i], -acceleration_[i] * dt, acceleration_[i] * dt);
    }
    last_update_ = now;
    geometry_msgs::msg::Twist msg;
    msg.linear.x = current_[0];
    msg.linear.y = current_[1];
    msg.angular.z = current_[2];
    publisher_->publish(msg);
}

}  // namespace studica_control
