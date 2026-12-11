#ifndef STUDICA_CONTROL__WHEEL_PID_HPP_
#define STUDICA_CONTROL__WHEEL_PID_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace studica_control {

class WheelPid {
public:
    WheelPid(double kp, double ki, double kd, double limit)
        : kp_(kp), ki_(ki), kd_(kd), limit_(limit) {
        if (!std::isfinite(kp) || !std::isfinite(ki) || !std::isfinite(kd) ||
            !std::isfinite(limit) || kp < 0 || ki < 0 || kd < 0 || limit <= 0 || limit > 1) {
            throw std::invalid_argument("invalid wheel PID gains or duty limit");
        }
    }

    void reset() { integral_ = 0; previous_error_ = 0; initialized_ = false; }

    double update(double target, double measured, double dt) {
        if (!std::isfinite(target) || !std::isfinite(measured) || !std::isfinite(dt) || dt <= 0)
            throw std::invalid_argument("invalid wheel PID input");
        const double error = target - measured;
        const double derivative = initialized_ ? (error - previous_error_) / dt : 0.0;
        const double candidate = std::clamp(integral_ + ki_ * error * dt, -limit_, limit_);
        const double output = kp_ * error + candidate + kd_ * derivative;
        if (!std::isfinite(output)) throw std::invalid_argument("wheel PID overflow");
        if ((output <= limit_ || error < 0) && (output >= -limit_ || error > 0))
            integral_ = candidate;
        previous_error_ = error;
        initialized_ = true;
        return std::clamp(kp_ * error + integral_ + kd_ * derivative, -limit_, limit_);
    }

private:
    double kp_, ki_, kd_, limit_;
    double integral_{0}, previous_error_{0};
    bool initialized_{false};
};

}  // namespace studica_control
#endif
