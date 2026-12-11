#include "studica_control/wheel_pid.hpp"
#include <cassert>
#include <cmath>
#include <stdexcept>

int main() {
    studica_control::WheelPid proportional(0.1, 0.0, 0.0, 0.5);
    assert(std::abs(proportional.update(2.0, 0.5, 0.1) - 0.15) < 1e-9);
    assert(proportional.update(20.0, 0.0, 0.1) == 0.5);
    assert(proportional.update(-20.0, 0.0, 0.1) == -0.5);

    studica_control::WheelPid integral(0.0, 1.0, 0.0, 0.5);
    assert(std::abs(integral.update(1.0, 0.0, 0.1) - 0.1) < 1e-9);
    integral.reset();
    assert(std::abs(integral.update(1.0, 0.0, 0.1) - 0.1) < 1e-9);

    studica_control::WheelPid bounded(2.0, 1.0, 0.0, 0.5);
    for (int i = 0; i < 100; ++i) assert(bounded.update(10.0, 0.0, 0.1) == 0.5);
    assert(bounded.update(-0.1, 0.0, 0.1) < 0.0);

    studica_control::WheelPid derivative(0.0, 0.0, 0.1, 0.5);
    assert(derivative.update(1.0, 0.0, 0.1) == 0.0);
    assert(derivative.update(1.0, 0.1, 0.1) < 0.0);
    derivative.reset();
    assert(derivative.update(1.0, 0.1, 0.1) == 0.0);

    bool rejected = false;
    try { integral.update(1.0, 0.0, 0.0); }
    catch (const std::invalid_argument &) { rejected = true; }
    assert(rejected);
}
