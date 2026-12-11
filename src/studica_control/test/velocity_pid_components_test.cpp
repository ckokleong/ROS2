#include "studica_control/drivetrain_component.hpp"
#include "studica_control/velocity_smoother_component.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using Encoder = studica_control::msg::EncoderDistanceStamped;
using Twist = geometry_msgs::msg::Twist;

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions loop_options;
    loop_options.parameter_overrides({
        {"velocity_smoother.input_topic", "same_topic"},
        {"velocity_smoother.output_topic", "/same_topic"},
        {"velocity_smoother.max_velocity", std::vector<double>{1.0, 1.0, 1.0}},
        {"velocity_smoother.max_acceleration", std::vector<double>{1.0, 1.0, 1.0}},
    });
    auto loop_config = std::make_shared<rclcpp::Node>("loop_config", loop_options);
    bool rejected_loop = false;
    try { studica_control::VelocitySmoother invalid(loop_config.get()); }
    catch (const std::invalid_argument &) { rejected_loop = true; }
    if (!rejected_loop) throw std::runtime_error("smoother accepted a feedback loop");

    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"velocity_smoother.input_topic", "/test_raw"},
        {"velocity_smoother.output_topic", "/test_smoothed"},
        {"velocity_smoother.max_velocity", std::vector<double>{1.0, 1.0, 1.0}},
        {"velocity_smoother.max_acceleration", std::vector<double>{1.0, 1.0, 1.0}},
        {"velocity_smoother.input_timeout_sec", 0.3},
        {"drivetrain.type", "differential4"},
        {"drivetrain.titan_name", "test_titan"},
        {"drivetrain.cmd_vel_topic", "/test_smoothed"},
        {"drivetrain.motor_indices", std::vector<int64_t>{0, 1, 2, 3}},
        {"drivetrain.wheel_directions", std::vector<int64_t>{-1, 1, 1, 1}},
        {"drivetrain.wheel_radius_m", 0.05},
        {"drivetrain.track_width_m", 0.4},
        {"drivetrain.max_wheel_speed_rad_s", 20.0},
        {"drivetrain.max_duty", 0.5},
        {"drivetrain.pid.enabled", true},
        {"drivetrain.pid.encoder_directions", std::vector<int64_t>{1, 1, 1, 1}},
        {"drivetrain.pid.kp", std::vector<double>{0.1, 0.1, 0.1, 0.1}},
        {"drivetrain.pid.ki", std::vector<double>{0.0, 0.0, 0.0, 0.0}},
        {"drivetrain.pid.kd", std::vector<double>{0.0, 0.0, 0.0, 0.0}},
        {"drivetrain.pid.feedback_timeout_sec", 0.2},
        {"drivetrain.pid.max_feedback_speed_m_s", 2.0},
    });
    auto config = std::make_shared<rclcpp::Node>("test_config", options);
    config->declare_parameter("titan.sensors", std::vector<std::string>{"test_titan"});
    config->declare_parameter("titan.test_titan.topic_timeout_sec", 0.3);
    for (int i = 0; i < 4; ++i) {
        const auto prefix = "titan.test_titan.m_" + std::to_string(i);
        config->declare_parameter(prefix + ".encoder_mode", "quadrature");
        config->declare_parameter(prefix + ".dist_per_tick", 0.001);
    }
    auto smoother = std::make_shared<studica_control::VelocitySmoother>(config.get());
    auto drive = std::make_shared<studica_control::Drivetrain>(config.get());
    auto test = std::make_shared<rclcpp::Node>("control_test");
    auto command = test->create_publisher<Twist>("/test_raw", 10);
    std::array<rclcpp::Publisher<Encoder>::SharedPtr, 4> encoders;
    for (size_t i = 0; i < 4; ++i)
        encoders[i] = test->create_publisher<Encoder>("/test_titan/m_" + std::to_string(i) + "/encoder_stamped", 10);
    double output = 0, duty = 0;
    auto smooth_sub = test->create_subscription<Twist>("/test_smoothed", 10,
        [&](Twist::SharedPtr msg) { output = msg->linear.x; });
    auto duty_sub = test->create_subscription<std_msgs::msg::Float64>("/test_titan/m_0/cmd", 10,
        [&](std_msgs::msg::Float64::SharedPtr msg) { duty = msg->data; });
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(test);
    executor.add_node(smoother);
    executor.add_node(drive);
    auto spin = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            executor.spin_some();
            std::this_thread::sleep_for(2ms);
        }
    };
    auto samples = [&](int64_t nanoseconds, double distance = 0.0) {
        Encoder msg;
        msg.header.stamp = rclcpp::Time(nanoseconds);
        msg.distance = distance;
        for (auto &pub : encoders) pub->publish(msg);
        spin(30);
    };
    spin(500);
    Twist cmd;
    cmd.linear.x = 1.0;
    command->publish(cmd);
    spin(80);
    if (output <= 0 || output >= 0.3 || duty != 0) throw std::runtime_error("smoothing or missing feedback");
    samples(1000000000LL);
    samples(1100000000LL);
    spin(40);
    if (duty >= 0 || duty < -0.5) throw std::runtime_error("PID did not use fresh feedback and motor direction");
    cmd.linear.x = 0.1;
    command->publish(cmd);
    spin(100);
    samples(1200000000LL, 0.01);
    if (std::abs(duty) > 0.02) throw std::runtime_error("PID ignored measured wheel speed");
    cmd.linear.x = 1.0;
    for (int i = 0; i < 6; ++i) {
        command->publish(cmd);
        spin(45);
    }
    if (duty != 0 || output <= 0) throw std::runtime_error("stale feedback failed to stop PID");
    for (int i = 0; i < 5; ++i) {
        samples(1300000000LL + i * 100000000LL);
        spin(35);
    }
    if (duty != 0 || output != 0) throw std::runtime_error("stale input failed to stop smoother");
    samples(1800000000LL);
    command->publish(cmd);
    spin(80);
    if (output <= 0 || duty >= 0) throw std::runtime_error("control did not restart");
    cmd.linear.x = 0;
    command->publish(cmd);
    spin(60);
    if (output != 0 || duty != 0) throw std::runtime_error("zero command failed to stop immediately");
    rclcpp::shutdown();
}
