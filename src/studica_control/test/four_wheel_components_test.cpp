#include "studica_control/drivetrain_component.hpp"
#include "studica_control/wheel_odometry_component.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace std::chrono_literals;
using Encoder = studica_control::msg::EncoderDistanceStamped;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    for (const std::string type : {"differential4", "mecanum4", "xdrive4"}) {
        rclcpp::NodeOptions options;
        options.parameter_overrides({
            {"drivetrain.type", type},
            {"drivetrain.titan_name", "test_titan"},
            {"drivetrain.motor_indices", std::vector<int64_t>{3, 0, 1, 2}},
            {"drivetrain.wheel_directions", std::vector<int64_t>{1, 1, 1, 1}},
            {"drivetrain.wheel_radius_m", 0.05},
            {"drivetrain.track_width_m", 0.4},
            {"drivetrain.wheelbase_m", 0.6},
            {"drivetrain.max_wheel_speed_rad_s", 20.0},
            {"drivetrain.max_duty", 0.5},
            {"odometry.encoder_directions", std::vector<int64_t>{1, -1, 1, 1}},
            {"odometry.max_wheel_speed_m_s", 2.0},
            {"odometry.twist_variances", std::vector<double>{0.02, 0.02, 0.05}},
        });
        auto config = std::make_shared<rclcpp::Node>("test_config", options);
        config->declare_parameter("drivetrain.enabled", true);
        config->declare_parameter("imu.enabled", true);
        config->declare_parameter("imu.gyro_variance", 0.01);
        config->declare_parameter("titan.sensors", std::vector<std::string>{"test_titan"});
        config->declare_parameter("titan.test_titan.topic_timeout_sec", 0.3);
        for (int i = 0; i < 4; ++i) {
            const auto prefix = "titan.test_titan.m_" + std::to_string(i);
            config->declare_parameter(prefix + ".encoder_mode", "quadrature");
            config->declare_parameter(prefix + ".dist_per_tick", 0.001);
        }
        auto drive = std::make_shared<studica_control::Drivetrain>(config.get());
        auto odometry = std::make_shared<studica_control::WheelOdometry>(config.get());
        auto test = std::make_shared<rclcpp::Node>("four_wheel_test");
        const std::array<int, 4> ports{3, 0, 1, 2};
        std::array<rclcpp::Publisher<Encoder>::SharedPtr, 4> pubs;
        for (size_t i = 0; i < 4; ++i) {
            pubs[i] = test->create_publisher<Encoder>(
                "/test_titan/m_" + std::to_string(ports[i]) + "/encoder_stamped", 10);
        }
        std::vector<Twist> output;
        auto sub = test->create_subscription<Twist>("/wheel_twist", 10,
            [&](Twist::SharedPtr msg) { output.push_back(*msg); });
        auto cmd = test->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        std::array<double, 4> duty{};
        std::array<rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr, 4> duty_subs;
        for (size_t i = 0; i < 4; ++i) {
            duty_subs[i] = test->create_subscription<std_msgs::msg::Float64>(
                "/test_titan/m_" + std::to_string(ports[i]) + "/cmd", 10,
                [&, i](std_msgs::msg::Float64::SharedPtr msg) { duty[i] = msg->data; });
        }
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(test);
        executor.add_node(odometry);
        executor.add_node(drive);
        auto spin = [&](int ms) {
            const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
            while (std::chrono::steady_clock::now() < end) {
                executor.spin_some();
                std::this_thread::sleep_for(2ms);
            }
        };
        spin(500);
        for (const auto &pub : pubs) {
            if (pub->get_subscription_count() != 1) throw std::runtime_error("missing wheel subscriber");
        }
        geometry_msgs::msg::Twist command;
        command.linear.x = 0.3;
        command.linear.y = 0.1;
        command.angular.z = 0.2;
        cmd->publish(command);
        spin(100);
        const studica_control::FourWheelGeometry geometry{type, 0.4, 0.6};
        const auto commanded = studica_control::four_wheel_speeds(geometry, 0.3, 0.1, 0.2);
        for (size_t i = 0; i < 4; ++i) {
            if (std::abs(duty[i] - commanded[i] * 0.5) > 1e-6) {
                throw std::runtime_error("incorrect motor duty or port order");
            }
        }
        command.linear.x = 10.0;
        command.linear.y = 0.0;
        command.angular.z = 0.0;
        cmd->publish(command);
        spin(100);
        for (double value : duty) {
            if (std::abs(value - 0.5) > 1e-6) throw std::runtime_error("incorrect saturated duty");
        }
        spin(400);
        for (double value : duty) {
            if (std::abs(value) > 1e-9) throw std::runtime_error("stale command did not stop");
        }
        const auto velocities = studica_control::four_wheel_speeds(geometry, 0.3, 0.0, 0.2);
        auto publish = [&](double time, double seconds, uint64_t epoch, size_t count) {
            for (size_t i = 0; i < count; ++i) {
                Encoder msg;
                msg.header.stamp = rclcpp::Time(static_cast<int64_t>(time * 1e9));
                msg.distance = velocities[i] * seconds * (i == 1 ? -1.0 : 1.0);
                msg.epoch = epoch;
                pubs[i]->publish(msg);
            }
            spin(100);
        };
        publish(10.0, 0, 0, 4);
        publish(10.1, 0.1, 0, 3);
        if (!output.empty()) throw std::runtime_error("published without fourth wheel");
        Encoder last;
        last.header.stamp = rclcpp::Time(static_cast<int64_t>(10.1 * 1e9));
        last.distance = velocities[3] * 0.1;
        pubs[3]->publish(last);
        spin(100);
        if (output.size() != 1 || std::abs(output.back().twist.twist.linear.x - 0.3) > 1e-6 ||
            std::abs(output.back().twist.twist.angular.z - 0.2) > 1e-6) {
            throw std::runtime_error("incorrect four-wheel odometry");
        }
        publish(10.2, 0, 1, 4);
        if (output.size() != 1) throw std::runtime_error("encoder reset not detected");
        executor.remove_node(odometry);
        executor.remove_node(drive);
        executor.remove_node(test);
    }
    rclcpp::shutdown();
}
