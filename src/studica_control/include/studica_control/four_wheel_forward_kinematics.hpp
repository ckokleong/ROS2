#ifndef STUDICA_CONTROL__FOUR_WHEEL_FORWARD_KINEMATICS_HPP_
#define STUDICA_CONTROL__FOUR_WHEEL_FORWARD_KINEMATICS_HPP_

#include <array>
#include "studica_control/four_wheel_geometry.hpp"

namespace studica_control {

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
