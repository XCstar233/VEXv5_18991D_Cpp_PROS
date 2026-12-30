#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
//wxc：自动一定要能运行！-2026.12.29
constexpr double FORWARD_TOL_MM = 12.0;
constexpr double FORWARD_END_OMEGA = 0.4;   // rad/s，轮子角速度
constexpr int FORWARD_TIMEOUT_MS = 10000;
constexpr double STRAIGHT_YAW_LIMIT = 1.0;  // rad/s，直行时航向修正上限

double sideDeg(const pros::MotorGroup& group) {
    const double a = group.get_position(0);
    const double b = group.get_position(1);
    const double aa = std::isfinite(a) ? a : 0.0;
    const double bb = std::isfinite(b) ? b : 0.0;
    return (aa + bb) / 2.0;
}
double traveledRot() {
    const double l = std::abs(sideDeg(left_motors));
    const double r = std::abs(sideDeg(right_motors));
    return (l + r) / 2.0 / 360.0;   // 电机轴圈数
}
namespace lqr {
    namespace {
//基本常量
        constexpr double PI = 3.14159265358979323846;
        constexpr double DT = 0.01;         
        constexpr double K1 = 4.252;
        constexpr double K2 = 0.909;
//车辆信息
        constexpr double MAX_YAW_RATE = 4.0;//单位rad/s
        constexpr double MAX_WHEEL_RPM = 200.0;
        constexpr double MAX_55_RPM = 200.0;  // 5.5W 固定 200 rpm
        constexpr double MIN_YAW_RATE = 0.3;
        constexpr double TOL_DEG = 3.0;
        constexpr double TOL_RATE = 0.30;
        constexpr int TIMEOUT_MS = 6000;
        constexpr double PROFILE_TAU = 0.1;      // 与 LQR 模型一致
        constexpr double PROFILE_ALPHA = 8.0;   // 规划的最大角加速度 rad/s^2
//角度归一，不然你妈的角度转错了
        double wrap180(double deg) {
            double r = std::fmod(deg + 180.0, 360.0);
            if (r < 0.0) {
                r += 360.0;
            }
            return r - 180.0;
        }
//检测主机imu是不是想死了
        bool headingValid(double h) {
            return std::isfinite(h) && h >= 0.0 && h <= 360.0;
        }
//暂停函数
        void stopDrive() {
            left_motors.brake();
            right_motors.brake();
            left_55_motor.brake();
            right_55_motor.brake();
        }
    }
//原地转向
    bool turnToHeading(double target_deg) {
        left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        left_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
        right_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
        const double first = imu.get_heading();
        if (!headingValid(first)) {
            stopDrive();
            return false;
        }
        double last_heading = first;
        double omega = 0.0;
        const std::uint32_t t0 = pros::millis();
        while (true) {
            const double heading = imu.get_heading();
            if (!headingValid(heading) ||pros::millis() - t0 >= static_cast<std::uint32_t>(TIMEOUT_MS)) {
                stopDrive();
                return false;
            }
            const double e_deg = wrap180(heading - target_deg);
            //航向差估算角速度
            const double delta = wrap180(heading - last_heading);
            last_heading = heading;
            const double raw_omega = (delta * PI / 180.0) / DT;
            omega = 0.8 * omega + 0.2 * raw_omega;
            if (std::abs(e_deg) <= TOL_DEG && std::abs(omega) <= TOL_RATE) {
                break;
            }
            const double e_rad = e_deg * PI / 180.0;
            // LQR原理：u = -(K1 * e + K2 * omega)
            double u = -(K1 * e_rad + K2 * omega);
            u = std::clamp(u, -MAX_YAW_RATE, MAX_YAW_RATE);
            if (std::abs(e_deg) > TOL_DEG) {
                if (u > 0.0 && u < MIN_YAW_RATE) {
                    u = MIN_YAW_RATE;
                } 
                else if (u < 0.0 && u > -MIN_YAW_RATE) {
                    u = -MIN_YAW_RATE;
                }
            }
            // 期望角速度转换左右轮 RPM
            double rpm = u * (TRACK_WIDTH_M / 2.0) /(PI * WHEEL_DIAMETER_M) * 60.0;
            rpm = std::clamp(rpm, -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
            // 正 u = 顺时针 = 左轮前进、右轮后退
            const double rpm55 = std::clamp(rpm, -MAX_55_RPM, MAX_55_RPM);
            left_motors.move_velocity(static_cast<int>(std::lround(rpm)));
            right_motors.move_velocity(static_cast<int>(std::lround(-rpm)));
            left_55_motor.move_velocity(static_cast<int>(std::lround(rpm55)));
            right_55_motor.move_velocity(static_cast<int>(std::lround(-rpm55)));
            pros::delay(10);
            }
            
        stopDrive();
        return true;
    }
    //梯形速度
    bool turnToHeadingFast(double target_deg) {
        left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        left_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
        right_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
        const double first = imu.get_heading();
        if(!headingValid(first)) {
            stopDrive();
            return false;
        }
        const double delta_deg = wrap180(target_deg - first);
        const double total_rad = std::abs(delta_deg) * PI / 180.0;
        const double dir = (delta_deg >= 0.0) ? 1.0 : -1.0;
    // 计算三角/梯形速度规划
        double t_acc = 0.0;
        double t_cruise = 0.0;
        double t_total = 0.0;
        if (total_rad > 0.0 && PROFILE_ALPHA > 0.0) {
            const double w2 = MAX_YAW_RATE * MAX_YAW_RATE;
            if (total_rad <= w2 / PROFILE_ALPHA) {
            // 角度小，加速到峰值就减速：三角形
                t_acc = std::sqrt(total_rad / PROFILE_ALPHA);
                t_cruise = 0.0;
                t_total = 2.0 * t_acc;
            } 
            else {
            // 角度大：加速 -> 匀速 -> 减速：梯形
                t_acc = MAX_YAW_RATE / PROFILE_ALPHA;
                t_cruise =(total_rad - w2 / PROFILE_ALPHA) / MAX_YAW_RATE;
                t_total = 2.0 * t_acc + t_cruise;
            }
        }
        double last_heading = first;
        double omega = 0.0;
        const std::uint32_t t0 = pros::millis();
        while (true) {
            const double heading = imu.get_heading();
            const std::uint32_t now = pros::millis();
            if (!headingValid(heading) ||
                now - t0 >= static_cast<std::uint32_t>(TIMEOUT_MS)) {
                stopDrive();
                return false;
            }
            const double delta = wrap180(heading - last_heading);
            last_heading = heading;
            const double raw_omega = (delta * PI / 180.0) / DT;
            omega = 0.8 * omega + 0.2 * raw_omega;
        // 当前参考角度 s、参考角速度 wref、参考角加速度 aref
            const double t = static_cast<double>(now - t0) / 1000.0;
            double s = 0.0;
            double wref = 0.0;
            double aref = 0.0;
            if (t < t_total) {
                if (t < t_acc) {
                    s = 0.5 * PROFILE_ALPHA * t * t;
                    wref = PROFILE_ALPHA * t;
                    aref = PROFILE_ALPHA;
                }
                else if (t < t_acc + t_cruise) {
                    s = 0.5 * PROFILE_ALPHA * t_acc * t_acc +MAX_YAW_RATE * (t - t_acc);
                    wref = MAX_YAW_RATE;
                    aref = 0.0;
                } 
                else {
                    const double td = t - (t_acc + t_cruise);
                    s = 0.5 * PROFILE_ALPHA * t_acc * t_acc +MAX_YAW_RATE * t_cruise +MAX_YAW_RATE * td -0.5 * PROFILE_ALPHA * td * td;
                    wref = MAX_YAW_RATE - PROFILE_ALPHA * td;
                    aref = -PROFILE_ALPHA;
                }
            } 
            else {
                s = total_rad;
                wref = 0.0;
                aref = 0.0;
            }
        const double theta_ref = first + dir * (s * 180.0 / PI);
        const double e_rad =wrap180(heading - theta_ref) * PI / 180.0;
        const double omega_ref = dir * wref;
        const double alpha_ref = dir * aref;
        const double werr = omega - omega_ref;
        // 参考速度前馈 + LQR 反馈
        double u = omega_ref + PROFILE_TAU * alpha_ref- K1 * e_rad - K2 * werr;
        u = std::clamp(u, -MAX_YAW_RATE, MAX_YAW_RATE);
        double rpm = u * (TRACK_WIDTH_M / 2.0)/(PI * WHEEL_DIAMETER_M) * 60.0;
        rpm = std::clamp(rpm, -MAX_WHEEL_RPM, MAX_WHEEL_RPM);
        const double rpm55 = std::clamp(rpm, -MAX_55_RPM, MAX_55_RPM);
        left_motors.move_velocity(static_cast<int>(std::lround(rpm)));
        right_motors.move_velocity(static_cast<int>(std::lround(-rpm)));
        left_55_motor.move_velocity(static_cast<int>(std::lround(rpm55)));
        right_55_motor.move_velocity(static_cast<int>(std::lround(-rpm55)));
        if (t >= t_total &&std::abs(wrap180(heading - target_deg)) <= TOL_DEG &&std::abs(omega) <= TOL_RATE) {
            break;
        }
        pros::delay(10);
        }
    stopDrive();
    return true;
    }
}