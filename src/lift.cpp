#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
namespace lift {
    namespace {
        std::int8_t pctToVoltage(double pct) {
            if (!std::isfinite(pct)) {
                pct = 0.0;
            }
        return static_cast<std::int8_t>(std::lround(std::clamp(pct * 127.0 / 100.0, -127.0, 127.0)));
        }
    }
    void up(double speed) {
        lift_motors.move(pctToVoltage(speed));
    }
    void down(double speed) {
        lift_motors.move(pctToVoltage(-speed));
    }
    void stop() {
        lift_motors.brake();
    }
    double positionDeg() {
        const double left = lift_motors.get_position(0);
        const double right = lift_motors.get_position(1);
        const bool l_ok = std::isfinite(left);
        const bool r_ok = std::isfinite(right);
        if(!l_ok && !r_ok) return 0.0;
        if(!l_ok) return right;
        if(!r_ok) return left;
        const double al = std::abs(left);
        const double ar = std::abs(right);
        if (al >= 5.0 && ar < 0.1 * al) return left;
        if (ar >= 5.0 && al < 0.1 * ar) return right;
        const double aligned = (left * right < 0.0) ? -right : right;
        return (left + aligned) / 2.0;
    }
    double positionRot() { return positionDeg() / 360.0; }
    double heightCm() {
        const double span = LIFT_MAX_ROTATIONS - LIFT_MIN_ROTATIONS;
        if(span <= 0.0) return 0.0;
        const double ratio = (std::abs(positionRot()) - LIFT_MIN_ROTATIONS) / span;
        return std::clamp(ratio, 0.0, 1.0) * LIFT_HEIGHT_CM;
    }
    void tare() { 
        lift_motors.tare_position_all(); 
    }
} 