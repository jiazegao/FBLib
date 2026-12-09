#include "main.h"
#include "custom/Tracking_Util.hpp"
#include "custom/configs.hpp"
#include "custom/auton.hpp"

#include "custom/util_funcs.hpp"
#include "custom/auton_selector.hpp" // IWYU pragma: keep
#include "liblvgl/llemu.hpp"
#include "pros/abstract_motor.hpp"
#include "pros/misc.h"
#include "pros/motors.h"
#include "pros/motors.h"

#include "custom/lift_control.hpp"

// 1239E's six-bar robot on FBLib (see "Six-bar branch" in README.md)

void initialize() {
    chassis.calibrate();
    chassis.setPose({0, 0, FBLIB::vexToStdRad(0)});
	pros::lcd::initialize();

	initLocalization();  // FBLib: the MCL field map and RCL obstacles
	init_auton_selector();
	initControllerDisplay();
	initLog();	// Critical; DO NOT REMOVE
	initLiftPID();
	//initBrainDisplay();

	// Override gearset for 5.5 motors
	leftMotors.set_gearing(pros::MotorGears::green, 0);
	rightMotors.set_gearing(pros::MotorGears::green, 0);

	leftMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
	rightMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);

	liftMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
	liftMotors.set_encoder_units_all(pros::MotorEncoderUnits::degrees);
	liftMotors.set_zero_position_all(0.0);

	clawGrippersMotor.set_brake_mode(pros::MotorBrake::hold);
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
	enableLiftPID = true;

	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
	clawGrippersMotor.set_zero_position(13.0);
	// left5pinAWP();
	//left5pinElims();
	// right4pin();
	 runAuton();
}

void opcontrol() {

	chassis.cancelMotion();  // FBLib: the sticks do nothing while a motion left from autonomous runs
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
	enableLiftPID = false;
	//startBrainFBDisplay();

	hardResetClaw();
	setLift(0.0f, 127.0f);	// full speed for teleop PID hold (auton may have lowered it)
	resetLift();			// PID takes over and holds bottom once the reset finishes

	while (true) {

		updateTankDrive();
		updateLiftMotors();

		pros::delay(20);
	}
}
