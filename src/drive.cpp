#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace drive {
    std::int8_t pctToVoltage(double pct) {
        if (!std::isfinite(pct)) {
            pct = 0.0;
        }
    const double v = std::clamp(pct * 127.0 / 100.0, -127.0, 127.0);
    return static_cast<std::int8_t>(std::lround(v));
}
int applyDeadzone(int value) {
    if (std::abs(value) <= STICK_DEADZONE) {
        return 0;
    }
    const double mag =(std::abs(value) - STICK_DEADZONE) * 100.0 / (100 - STICK_DEADZONE);
    return static_cast<int>(value > 0 ? mag : -mag);
}
void set(double left_pct, double right_pct) {
    const std::int8_t l = pctToVoltage(left_pct);
    const std::int8_t r = pctToVoltage(right_pct);
    left_motors.move(l);
    right_motors.move(r);
    left_55_motor.move(l);
    right_55_motor.move(r);
}
void arcade(int throttle_pct, int steering_pct, double scale) {
    const double throttle = applyDeadzone(throttle_pct);
    const double steering = applyDeadzone(steering_pct) * STEER_SENSITIVITY;
    set((throttle + steering) * scale, (throttle - steering) * scale);
}
void stop() { 
    set(0.0, 0.0); 
    }
} 