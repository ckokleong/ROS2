#ifndef STUDICA_CONTROL__FOUR_WHEEL_GEOMETRY_HPP_
#define STUDICA_CONTROL__FOUR_WHEEL_GEOMETRY_HPP_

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

}  // namespace studica_control
#endif
