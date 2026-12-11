#include "studica_control/drivetrain_component.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace studica_control {

std::shared_ptr<rclcpp::Node> Drivetrain::initialize(rclcpp::Node *control) {
    return std::make_shared<Drivetrain>(control);
}

Drivetrain::Drivetrain(rclcpp::Node *control) : Node("drivetrain_controller") {
    const auto type = control->declare_parameter<std::string>("drivetrain.type", "");
    const auto titan = control->declare_parameter<std::string>("drivetrain.titan_name", "");
    const auto topic = control->declare_parameter<std::string>("drivetrain.cmd_vel_topic", "cmd_vel");
    const auto motors = control->declare_parameter<std::vector<int64_t>>(
        "drivetrain.motor_indices", std::vector<int64_t>{});
    const auto angles = control->declare_parameter<std::vector<double>>(
        "drivetrain.wheel_angles_deg", std::vector<double>{});
    const auto directions = control->declare_parameter<std::vector<int64_t>>(
        "drivetrain.wheel_directions", std::vector<int64_t>{});
    geometry_.wheel_radius_m = control->declare_parameter<double>("drivetrain.wheel_radius_m", 0.0);
    geometry_.wheel_distance_m = control->declare_parameter<double>("drivetrain.wheel_distance_m", 0.0);
    geometry_.max_wheel_speed_rad_s = control->declare_parameter<double>("drivetrain.max_wheel_speed_rad_s", 0.0);
    geometry_.max_duty = control->declare_parameter<double>("drivetrain.max_duty", 0.0);
    const double timeout = control->declare_parameter<double>("drivetrain.cmd_timeout_sec", 0.3);
    const int rate = control->declare_parameter<int>("drivetrain.publish_rate_hz", 50);
    pid_enabled_ = control->declare_parameter<bool>("drivetrain.pid.enabled", false);

    wheel_count_ = type == "omni3" ? 3 : 4;
    if (wheel_count_ == 4) {
        four_geometry_ = {type,
            control->declare_parameter<double>("drivetrain.track_width_m", 0.0),
            control->declare_parameter<double>("drivetrain.wheelbase_m", 0.0)};
        validate_four_wheel_geometry(four_geometry_);
    }
    const auto titan_names = control->get_parameter("titan.sensors").as_string_array();
    if (std::find(titan_names.begin(), titan_names.end(), titan) == titan_names.end() ||
        control->get_parameter("titan." + titan + ".topic_timeout_sec").as_double() <= 0.0) {
        throw std::invalid_argument("drivetrain Titan must exist and have topic_timeout_sec > 0");
    }
    if (titan.empty() || topic.empty() || motors.size() != wheel_count_ ||
        (wheel_count_ == 3 && angles.size() != 3) ||
        directions.size() != wheel_count_ || std::set<int64_t>(motors.begin(), motors.end()).size() != wheel_count_ ||
        !std::all_of(motors.begin(), motors.end(), [](int64_t n) { return n >= 0 && n <= 3; }) ||
        !std::all_of(directions.begin(), directions.end(), [](int64_t n) { return n == -1 || n == 1; }) ||
        !std::all_of(angles.begin(), angles.end(), [](double n) { return std::isfinite(n); }) ||
        !std::isfinite(geometry_.wheel_radius_m) || geometry_.wheel_radius_m <= 0 ||
        (wheel_count_ == 3 && (!std::isfinite(geometry_.wheel_distance_m) || geometry_.wheel_distance_m <= 0)) ||
        !std::isfinite(geometry_.max_wheel_speed_rad_s) || geometry_.max_wheel_speed_rad_s <= 0 ||
        !std::isfinite(geometry_.max_duty) || geometry_.max_duty <= 0 || geometry_.max_duty > 1 ||
        !std::isfinite(timeout) || timeout <= 0 || rate < 1 || rate > 1000) {
        throw std::invalid_argument("invalid drivetrain configuration; see params_template.yaml");
    }
    timeout_ = std::chrono::duration<double>(timeout);
    constexpr double deg_to_rad = 3.14159265358979323846 / 180.0;
    for (size_t i = 0; i < wheel_count_; ++i) {
        directions_[i] = static_cast<double>(directions[i]);
        if (wheel_count_ == 3) {
            geometry_.wheel_angles_rad[i] = std::remainder(angles[i], 360.0) * deg_to_rad;
            geometry_.wheel_directions[i] = directions_[i];
        }
        publishers_[i] = create_publisher<std_msgs::msg::Float64>(
            "/" + titan + "/m_" + std::to_string(motors[i]) + "/cmd", 1);
    }
    if (pid_enabled_) {
        const auto encoder_dirs = control->declare_parameter<std::vector<int64_t>>(
            "drivetrain.pid.encoder_directions", std::vector<int64_t>{});
        const auto kp = control->declare_parameter<std::vector<double>>(
            "drivetrain.pid.kp", std::vector<double>{});
        const auto ki = control->declare_parameter<std::vector<double>>(
            "drivetrain.pid.ki", std::vector<double>{});
        const auto kd = control->declare_parameter<std::vector<double>>(
            "drivetrain.pid.kd", std::vector<double>{});
        feedback_timeout_ = control->declare_parameter<double>("drivetrain.pid.feedback_timeout_sec", 0.2);
        max_feedback_speed_ = control->declare_parameter<double>("drivetrain.pid.max_feedback_speed_m_s", 0.0);
        if (encoder_dirs.size() != wheel_count_ || kp.size() != wheel_count_ ||
            ki.size() != wheel_count_ || kd.size() != wheel_count_ ||
            !std::isfinite(feedback_timeout_) || feedback_timeout_ <= 0 ||
            !std::isfinite(max_feedback_speed_) || max_feedback_speed_ <= 0 ||
            !std::all_of(encoder_dirs.begin(), encoder_dirs.end(), [](int64_t n) { return n == -1 || n == 1; })) {
            throw std::invalid_argument("invalid drivetrain PID configuration");
        }
        for (size_t i = 0; i < wheel_count_; ++i) {
            const auto prefix = "titan." + titan + ".m_" + std::to_string(motors[i]);
            if (control->get_parameter(prefix + ".encoder_mode").as_string() != "quadrature" ||
                !std::isfinite(control->get_parameter(prefix + ".dist_per_tick").as_double()) ||
                control->get_parameter(prefix + ".dist_per_tick").as_double() <= 0) {
                throw std::invalid_argument("drivetrain PID requires calibrated quadrature encoders");
            }
            encoder_directions_[i] = static_cast<double>(encoder_dirs[i]) * directions_[i];
            pids_.emplace_back(kp[i], ki[i], kd[i], geometry_.max_duty);
            encoder_subscriptions_[i] =
                create_subscription<studica_control::msg::EncoderDistanceStamped>(
                    "/" + titan + "/m_" + std::to_string(motors[i]) + "/encoder_stamped", 10,
                    [this, i](studica_control::msg::EncoderDistanceStamped::SharedPtr msg) {
                        on_encoder(i, msg);
                    });
        }
    }
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        topic, 1, std::bind(&Drivetrain::on_command, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::milliseconds(1000 / rate),
        std::bind(&Drivetrain::publish_commands, this));
    RCLCPP_INFO(get_logger(), "%s drivetrain listening on %s", type.c_str(), topic.c_str());
}

void Drivetrain::on_encoder(size_t wheel, const studica_control::msg::EncoderDistanceStamped::SharedPtr msg) {
    auto &previous = previous_encoders_[wheel];
    if (!std::isfinite(msg->distance)) {
        previous.reset();
        feedback_received_[wheel] = {};
        RCLCPP_ERROR(get_logger(), "invalid encoder sample for wheel %zu", wheel);
        return;
    }
    if (previous) {
        const double dt = (rclcpp::Time(msg->header.stamp) - rclcpp::Time(previous->header.stamp)).seconds();
        const double delta = msg->distance - previous->distance;
        if (msg->epoch == previous->epoch && dt > 0 && dt <= feedback_timeout_ &&
            std::isfinite(delta) && std::abs(delta) <= max_feedback_speed_ * dt) {
            measured_speed_[wheel] = encoder_directions_[wheel] * delta / dt / geometry_.wheel_radius_m;
            feedback_received_[wheel] = std::chrono::steady_clock::now();
        } else {
            feedback_received_[wheel] = {};
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "invalid or reset encoder for wheel %zu", wheel);
        }
    }
    previous = msg;
}

void Drivetrain::on_command(const geometry_msgs::msg::Twist::SharedPtr msg) {
    try {
        if (wheel_count_ == 3) {
            const auto result = omni_duties(geometry_, msg->linear.x, msg->linear.y, msg->angular.z);
            std::copy(result.begin(), result.end(), duties_.begin());
        } else {
            if (four_geometry_.type == "differential4" && std::abs(msg->linear.y) > 1e-9) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                    "differential4 cannot move sideways; ignoring linear.y");
            }
            const auto speeds = four_wheel_speeds(
                four_geometry_, msg->linear.x, msg->linear.y, msg->angular.z);
            double peak = 1.0;
            for (size_t i = 0; i < wheel_count_; ++i) {
                duties_[i] = directions_[i] * speeds[i] /
                    geometry_.wheel_radius_m / geometry_.max_wheel_speed_rad_s;
                if (!std::isfinite(duties_[i])) throw std::invalid_argument("wheel speed calculation overflow");
                peak = std::max(peak, std::abs(duties_[i]));
            }
            for (size_t i = 0; i < wheel_count_; ++i) duties_[i] *= geometry_.max_duty / peak;
        }
        last_command_ = std::chrono::steady_clock::now();
    } catch (const std::invalid_argument &error) {
        duties_.fill(0.0);
        last_command_ = {};
        RCLCPP_ERROR(get_logger(), "Stopping drivetrain: %s", error.what());
    }
}

void Drivetrain::publish_commands() {
    const auto now = std::chrono::steady_clock::now();
    if (last_command_ == std::chrono::steady_clock::time_point{} || now - last_command_ > timeout_) {
        duties_.fill(0.0);
    }
    std::array<double, 4> output = duties_;
    if (pid_enabled_) {
        bool ready = last_command_ != std::chrono::steady_clock::time_point{} && now - last_command_ <= timeout_;
        for (size_t i = 0; i < wheel_count_; ++i) {
            ready = ready && feedback_received_[i] != std::chrono::steady_clock::time_point{} &&
                std::chrono::duration<double>(now - feedback_received_[i]).count() <= feedback_timeout_;
        }
        if (!ready && std::any_of(duties_.begin(), duties_.begin() + wheel_count_,
                                  [](double duty) { return duty != 0.0; })) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "wheel PID waiting for fresh encoder feedback");
        }
        const double dt = std::chrono::duration<double>(now - last_pid_update_).count();
        if (!ready || last_pid_update_ == std::chrono::steady_clock::time_point{} ||
            dt <= 0 || dt > feedback_timeout_) {
            output.fill(0.0);
            for (auto &pid : pids_) pid.reset();
        } else {
            try {
                for (size_t i = 0; i < wheel_count_; ++i) {
                    if (duties_[i] == 0.0) {
                        pids_[i].reset();
                        output[i] = 0.0;
                    } else {
                        const double target = duties_[i] / geometry_.max_duty * geometry_.max_wheel_speed_rad_s;
                        output[i] = pids_[i].update(target, measured_speed_[i], dt);
                    }
                }
            } catch (const std::invalid_argument &error) {
                output.fill(0.0);
                for (auto &pid : pids_) pid.reset();
                RCLCPP_ERROR(get_logger(), "Stopping wheel PID: %s", error.what());
            }
        }
        last_pid_update_ = now;
    }
    for (size_t i = 0; i < wheel_count_; ++i) {
        std_msgs::msg::Float64 msg;
        msg.data = output[i];
        publishers_[i]->publish(msg);
    }
}

}  // namespace studica_control
