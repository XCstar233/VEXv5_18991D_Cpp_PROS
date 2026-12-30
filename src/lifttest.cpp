#include "main.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
namespace lifttest {
    namespace {
        constexpr double TEST_SPEED = 50.0;
        constexpr double AUTO_SPEED = 40.0;
        constexpr int STALL_MS = 400;
        constexpr int TIMEOUT_MS = 10000;
        constexpr double MAX_SAFE_ROT = 40.0;
        double rec_max_rot = 0.0;
        void resetRecords() {
            lift::tare();
            rec_max_rot = 0.0;
        }
        void trackExtremes() {
            const double rot = std::abs(lift::positionRot());
            if (rot > rec_max_rot) {
                rec_max_rot = rot;
            }
        } 
        void printResult() {
            printf("=== LIFT TEST RESULT ===\n");
            printf("LIFT_MIN_ROTATIONS = 0.00\n");
            printf("LIFT_MAX_ROTATIONS = %.3f\n", rec_max_rot);
            printf("LIFT_HEIGHT_CM = <实测行程>\n");
            if (rec_max_rot > 0.0 && LIFT_HEIGHT_CM > 0.0) {
                printf("cm/rot = %.3f\n", LIFT_HEIGHT_CM / rec_max_rot);
            }
            printf("========================\n");
        }
        void showScreen() {
            const double rot = std::abs(lift::positionRot());
            const double span = LIFT_MAX_ROTATIONS - LIFT_MIN_ROTATIONS;
            const bool calibrated = span > 0.0 && LIFT_HEIGHT_CM > 0.0;
            master.print(0, 0, "ROT%5.2f", rot);
            master.print(1, 0, "MAX%5.2f", rec_max_rot);
            if (calibrated) {
                master.print(2, 0, "H%6.1fcm", lift::heightCm());
            } 
            else {
                master.print(2, 0, "H ---.-cm");
            }
        }
        bool moveUntilStall(bool rising, const char* label) {
            double last_pos = lift::positionDeg();
            std::uint32_t last_move = pros::millis();
            const std::uint32_t t0 = last_move;
            if(rising){
                lift::up(AUTO_SPEED);
            } 
            else{
                lift::down(AUTO_SPEED);
            }
            while(true){
                const std::uint32_t now = pros::millis();
                const double pos = lift::positionDeg();
                if (std::abs(pos - last_pos) > 2.0) {
                    last_pos = pos;
                    last_move = now;
                }
                else if (now - last_move >= static_cast<std::uint32_t>(STALL_MS)) {
                    lift::stop();
                    return true;
                }
                if(now - t0 >= static_cast<std::uint32_t>(TIMEOUT_MS)){
                    lift::stop();
                    printf("!! %s timeout\n", label);
                    return false;
                }
                if(std::abs(lift::positionRot()) >= MAX_SAFE_ROT) {
                    lift::stop();
                    printf("!! %s over %.1f rot\n", label, MAX_SAFE_ROT);
                    return false;
                }
                trackExtremes();
                pros::delay(10);
            }
        }
        void autoTest(){
            printf("AUTO: down to bottom...\n");
            moveUntilStall(false, "down");
            resetRecords();
            printf("AUTO: up to top...\n");
            moveUntilStall(true, "up");
            rec_max_rot = std::max(rec_max_rot, std::abs(lift::positionRot()));
            printf("AUTO: back to bottom...\n");
            moveUntilStall(false, "down");
            lift::tare();
            printResult();
            showScreen();
        }
    }
    void run() {
        master.clear();
        lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        printf("=== LIFT TEST (RUN_MODE 1) ===\n");
        printf("L1 up, L2 down\n");
        printf("A: put at bottom then zero\n");
        printf("B: print result\n");
        printf("X: auto down -> zero -> up -> down\n");
        rec_max_rot = 0.0;
        showScreen();
        std::uint32_t last_screen = 0;
        std::uint32_t last_log = 0;
        while(true){
            if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
                autoTest();
            }
            if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                resetRecords();
                printf("zeroed\n");
            }
            if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                printResult();
            }
            if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                lift::up(TEST_SPEED);
            } 
            else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                lift::down(TEST_SPEED);
            }
            else {
                lift::stop();
            }
            trackExtremes();
            if(pros::millis() - last_screen >= 100) {
                last_screen = pros::millis();
                showScreen();
            }
            if(pros::millis() - last_log >= 500) {
                last_log = pros::millis();
                printf("rot=%.3f L=%.1f R=%.1f\n", lift::positionRot(),lift_motors.get_position(0), lift_motors.get_position(1));
            }
            pros::delay(20);
        }
    }
}