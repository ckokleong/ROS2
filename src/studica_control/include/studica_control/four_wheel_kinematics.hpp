#ifndef STUDICA_CONTROL__FOUR_WHEEL_KINEMATICS_HPP_
#define STUDICA_CONTROL__FOUR_WHEEL_KINEMATICS_HPP_

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace studica_control {

// Wheel order is front-left, front-right, rear-left, rear-right.
struct FourWheelGeometry {
    std::string type;
    double track_width{};
    double wheelbase{};
};

inline void validate_four_wheel_geometry(const FourWheelGeometry &g) {
    if ((g.type != "differential4" && g.type != "mecanum4" && g.type != "xdrive4") ||
        !std::isfinite(g.track_width) || g.track_width <= 0.0 ||
        (g.type != "differential4" && (!std::isfinite(g.wheelbase) || g.wheelbase <= 0.0))) {
        throw std::invalid_argument("invalid four-wheel drivetrain geometry or type");
    }
}

inline std::array<double, 4> four_wheel_speeds(
    const FourWheelGeometry &g, double x, double y, double yaw) {
    validate_four_wheel_geometry(g);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw)) {
        throw std::invalid_argument("non-finite velocity command");
    }
    if (g.type == "differential4") {
        const double turn = g.track_width * yaw / 2.0;
        return {x - turn, x + turn, x - turn, x + turn};
    }
    const double turn = (g.track_width + g.wheelbase) * yaw / 2.0;
    const double scale = g.type == "xdrive4" ? std::sqrt(0.5) : 1.0;
    return {scale * (x - y - turn), scale * (x + y + turn),
            scale * (x + y - turn), scale * (x - y + turn)};
}

inline std::array<double, 3> four_wheel_body_velocity(
    const FourWheelGeometry &g, const std::array<double, 4> &wheel) {
    validate_four_wheel_geometry(g);
    for (double value : wheel) {
        if (!std::isfinite(value)) throw std::invalid_argument("non-finite wheel velocity");
    }
    if (g.type == "differential4") {
        const double left = (wheel[0] + wheel[2]) / 2.0;
        const double right = (wheel[1] + wheel[3]) / 2.0;
        return {(left + right) / 2.0, 0.0, (right - left) / g.track_width};
    }
    const double scale = g.type == "xdrive4" ? std::sqrt(0.5) : 1.0;
    const double turn = (g.track_width + g.wheelbase) / 2.0;
    return {(wheel[0] + wheel[1] + wheel[2] + wheel[3]) / (4.0 * scale),
            (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) / (4.0 * scale),
            (-wheel[0] + wheel[1] - wheel[2] + wheel[3]) / (4.0 * scale * turn)};
}

}  // namespace studica_control
#endif
