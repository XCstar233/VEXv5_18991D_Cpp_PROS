#include "main.h"
pros::adi::DigitalOut pneumatic(PNEUMATIC_PORT);
//电磁气阀的引用
pros::Controller master(pros::E_CONTROLLER_MASTER);
pros::MotorGroup toggle_motors({TOGGLE_PORT, TOGGLE_PORT_2});
pros::MotorGroup lift_motors({LIFT_LEFT_PORT, LIFT_RIGHT_PORT},MECH_GEARSET,pros::v5::MotorUnits::degrees);
//底盘定义
pros::MotorGroup left_motors({LEFT_FRONT_PORT, LEFT_BACK_PORT},DRIVE_GEARSET, pros::v5::MotorUnits::degrees);
pros::MotorGroup right_motors({RIGHT_FRONT_PORT, RIGHT_BACK_PORT},DRIVE_GEARSET, pros::v5::MotorUnits::degrees);
pros::Motor left_55_motor(LEFT_55_PORT);
pros::Motor right_55_motor(RIGHT_55_PORT);
//LQR is coming!            2026.12.27
pros::Imu imu(IMU_PORT);