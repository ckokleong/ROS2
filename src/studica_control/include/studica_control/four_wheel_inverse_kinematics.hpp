#ifndef STUDICA_CONTROL__FOUR_WHEEL_INVERSE_KINEMATICS_HPP_
#define STUDICA_CONTROL__FOUR_WHEEL_INVERSE_KINEMATICS_HPP_

#include <array>
#include <cmath>
#include <stdexcept>
#include "studica_control/four_wheel_geometry.hpp"

namespace studica_control {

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

}  // namespace studica_control
#endif
