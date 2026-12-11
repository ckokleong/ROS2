#include "studica_control/four_wheel_forward_kinematics.hpp"
#include "studica_control/four_wheel_inverse_kinematics.hpp"

#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

int main() {
    using namespace studica_control;
    auto check = [](double actual, double expected) {
        if (std::abs(actual - expected) > 1e-10) throw std::runtime_error("kinematics mismatch");
    };
    for (const std::string type : {"differential4", "mecanum4", "xdrive4"}) {
        FourWheelGeometry g{type, 0.4, 0.6};
        const double s = type == "xdrive4" ? std::sqrt(0.5) : 1.0;
        const auto forward = four_wheel_speeds(g, 1, 0, 0);
        for (double v : forward) check(v, s);
        const auto strafe = four_wheel_speeds(g, 0, 1, 0);
        if (type == "differential4") {
            for (double v : strafe) check(v, 0.0);
        } else {
            const std::array<double, 4> expected{-s, s, s, -s};
            for (size_t i = 0; i < 4; ++i) check(strafe[i], expected[i]);
        }
        const auto rotation = four_wheel_speeds(g, 0, 0, 1);
        const double turn = type == "differential4" ? 0.2 : 0.5 * s;
        const std::array<double, 4> expected{-turn, turn, -turn, turn};
        for (size_t i = 0; i < 4; ++i) check(rotation[i], expected[i]);
        const auto mixed = four_wheel_speeds(g, 0.3, type == "differential4" ? 0.0 : -0.2, 0.4);
        const auto body = four_wheel_body_velocity(g, mixed);
        check(body[0], 0.3);
        check(body[1], type == "differential4" ? 0.0 : -0.2);
        check(body[2], 0.4);
    }
    try {
        (void)four_wheel_speeds({"mecanum4", 0.0, 0.5}, 1, 0, 0);
        return 1;
    } catch (const std::invalid_argument &) {}
    try {
        (void)four_wheel_speeds({"unknown", 0.4, 0.5}, 1, 0, 0);
        return 2;
    } catch (const std::invalid_argument &) {}
    try {
        (void)four_wheel_speeds({"xdrive4", 0.4, 0.5},
                                std::numeric_limits<double>::quiet_NaN(), 0, 0);
        return 3;
    } catch (const std::invalid_argument &) {}
}
