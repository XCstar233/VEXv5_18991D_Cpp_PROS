#include "main.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
namespace {
    int analogToPercent(std::int32_t analog) {
        const double pct = analog * 100.0 / 127.0;
        return static_cast<int>(std::lround(std::clamp(pct, -100.0, 100.0)));
    }
    std::uint32_t last_lcd = 0;
} 
 void initialize() {
	pros::lcd::initialize();
	setPneumatic(true);
    toggle_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    lift_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    toggle::applySpeed();
    left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    left_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    right_55_motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    if(RUN_MODE==0){
        imu.reset(true);
    }
}

/**
 * Runs while the robot is in the disabled state of Field Management System or
 * the VEX Competition Switch, following either autonomous or opcontrol. When
 * the robot is enabled, this task will exit.
 */
void disabled() {}

/**
 * Runs after initialize(), and before autonomous when connected to the Field
 * Management System or the VEX Competition Switch. This is intended for
 * competition-specific initialization routines, such as an autonomous selector
 * on the LCD.
 *
 * This task will exit when the robot is enabled and autonomous or opcontrol
 * starts.
 */
void competition_initialize() {
	
}
	
/**
 * Runs the user autonomous code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the autonomous
 * mode. Alternatively, this function may be called in initialize or opcontrol
 * for non-competition testing purposes.
 *
 * If the robot is disabled or communications is lost, the autonomous task
 * will be stopped. Re-enabling the robot will restart the task, not re-start it
 * from where it left off.
 */
void autonomous() {
    lqr::turnToHeadingFast(90.0);//暂时先在这里测试，等到写完了再到cpp里单独写
    }
    
/**
 * Runs the operator control code. This function will be started in its own task
 * with the default priority and stack size whenever the robot is enabled via
 * the Field Management System or the VEX Competition Switch in the operator
 * control mode.
 *
 * If no competition control is connected, this function will run immediately
 * following initialize().
 *
 * If the robot is disabled or communications is lost, the
 * operator control task will be stopped. Re-enabling the robot will restart the
 * task, not resume it from where it left off.
 */
void opcontrol() {
	//MODE1 LFT_test
    if(RUN_MODE==1){
        while(true){
            lifttest::run();
        }
    }
    //预留
    if (RUN_MODE != 0) {
        while (true) {
            pros::delay(1000);
        }
    }
    master.clear();
    bool pneumatic_open = true;
    while (true) {
        //底盘驱动
        const int throttle = analogToPercent(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
        const int steering = analogToPercent(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        drive::arcade(throttle, steering, DRIVE_SPEED / 100.0);
        //气阀控制
        if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            pneumatic_open = !pneumatic_open;
            setPneumatic(pneumatic_open);
        }
        //TGL控制
        const char* toggle_state = "STOP";
        if(master.get_digital(pros::E_CONTROLLER_DIGITAL_X)) {
            toggle::applySpeed();
            toggle::spin(true);
            toggle_state = "FWD";
        } 
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
            toggle::applySpeed();
            toggle::spin(false);
            toggle_state = "REV";
        } 
        else {
            toggle::stop();
        }
        //LFT控制
        const char* lift_state = "STOP";
        if(master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)){
            lift::up();
            lift_state = "UP";
        } 
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            lift::down();
            lift_state = "DN";
        } 
        else {
            lift::stop();
        }
        //TGL显示
        if(pros::millis() - last_lcd >= 200) {
            last_lcd = pros::millis();
            master.print(0, 0, "T%4d S%4d", throttle, steering);
            master.print(1, 0, "TGL %-4s", toggle_state);
            master.print(2, 0, "L:%-4s A:%-3s", lift_state,pneumatic_open ? "ON" : "OFF");
        }
        pros::delay(10);
    }
}

