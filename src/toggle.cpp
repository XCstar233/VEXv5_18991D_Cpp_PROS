#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace toggle {
    namespace {
        int g_speed = static_cast<int>(TOGGLE_SPEED);
        std::int8_t pctToVoltage(double pct) {
        if (!std::isfinite(pct)) {
            pct = 0.0;
        }
        return static_cast<std::int8_t>(
        std::lround(std::clamp(pct * 127.0 / 100.0, -127.0, 127.0)));
    }

}
int applySpeed(double speed) {
    if (!std::isfinite(speed)) {
    speed = TOGGLE_SPEED;
    }
    g_speed = static_cast<int>(std::clamp(speed, 1.0, 100.0));
    return g_speed;
}
void spin(bool forward) {
    toggle_motors.move(pctToVoltage(forward ? g_speed : -g_speed));
    }
void stop() { toggle_motors.brake(); 
    }
}