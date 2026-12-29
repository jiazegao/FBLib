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
#include <string>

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

	// The vexsim simulator's settings of this program (nothing on the robot: see
	// FBLib/Simulator.hpp). Reading them here tells vexsim's app of them as the program starts,
	// so its Settings form has them before a run; startMcl() and opcontrol() read them again.
	FBLIB::simulator::group("Localization");
	trackingMode();
	replayLocalization();
	FBLIB::simulator::group("Driver control");
	driverBrakeMode();
	FBLIB::simulator::group("");
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
	// In the vexsim simulator, a benchmark gives the robot one motion to make in place of a routine
	// (nothing on the robot: see FBLib/Simulator.hpp)
	if (FBLIB::simulator::runBenchmark(chassis)) return;

	enableLiftPID = true;

	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
	clawGrippersMotor.set_zero_position(13.0);
	// left5pinAWP();
	// left5pinElims();
	// right4pinElims();
	 runAuton();
}

void opcontrol() {

	chassis.cancelMotion();  // FBLib: the sticks do nothing while a motion left from autonomous runs
	chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
	// In the vexsim simulator a run can hold or brake the drive instead (the setting `brake`), so
	// that a replayed autonomous path stops as autonomous does (nothing on the robot)
	const std::string brake = driverBrakeMode();
	if (brake == "hold") chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
	if (brake == "brake") chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
	enableLiftPID = false;
	//startBrainFBDisplay();

	// In the vexsim simulator a real robot's MCL log can be replayed through this program: a
	// virtual driver drives the simulated robot along the logged path with the sticks (vexsim run
	// --follow LOG), and with the setting `localize` MCL starts where the log does, as a routine
	// starts it but without its wall resets: `left` or `right` with that side's exclusion lines
	// (a log of a left or right routine), `on` with none (nothing on the robot)
	FBLIB::Pose replayStart;
	const std::string localize = replayLocalization();
	if (localize != "off" && FBLIB::simulator::startPose(replayStart)) {
		if (localize == "left") setMclObstacles(&leftAutonObstacles, nullptr);
		if (localize == "right") setMclObstacles(&rightAutonObstacles, nullptr);
		startMcl(replayStart.x, replayStart.y, FBLIB::stdRadToVexDeg(replayStart.theta), false, false, false, false);
	}

	hardResetClaw();
	setLift(0.0f, 127.0f);	// full speed for teleop PID hold (auton may have lowered it)
	resetLift();			// PID takes over and holds bottom once the reset finishes

	while (true) {

		updateTankDrive();
		updateLiftMotors();

		pros::delay(20);
	}
}
