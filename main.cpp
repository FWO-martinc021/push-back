#include "main.h"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "lemlib/api.hpp"
#include "pros/rtos.hpp"
#include "pros/motors.hpp"
#include "robodash/api.h"
//motor controller penumatics
pros::MotorGroup leftMotors({-19,-10,-17},pros::MotorGearset::blue);
pros::MotorGroup rightMotors({13,9,15}, pros::MotorGearset::blue); 
pros::Controller controller(pros::E_CONTROLLER_MASTER);
pros::Motor intakeMotor(20, pros::MotorGearset::blue);
pros::Motor scoremotor(8, pros::MotorGearset::blue);
pros::adi::DigitalOut clamp('A');
pros::adi::DigitalOut des('B');
pros::adi::DigitalOut loader('C');
bool clampState = false;
bool clampdescore = false;
bool clamploader = false;



// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttle_curve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steer_curve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// custom functions


// imu
pros::Imu imu(7);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors,          // left motor group
                              &rightMotors,         // right motor group
                              12,                         // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 2.75" omnis
                              450, // drivetrain rpm 
                              2    // horizontal drift is 2 (for now)
);



// odometry settings  
lemlib::OdomSensors sensors(
    nullptr, // vertical tracking wheel 1, set to null
    nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
    nullptr, // horizontal tracking wheel 1, null
    nullptr, // horizontal tracking wheel 2, null
    &imu// inertial sensor
);

// lateral PID controller
lemlib::ControllerSettings
    lateral_controller(7,  // proportional gain (kP)
                       0,   // integral gain (kI)
                       3,   // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in inches
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in inches
                       500, // large error range timeout, in milliseconds
                       20   // maximum acceleration (slew)
    );

// angular PID controller
lemlib::ControllerSettings
    angular_controller(2,   // proportional gain (kP)
                       0,   // integral gain (kI)
                       10,  // derivative gain (kD)
                       3,   // anti windup
                       1,   // small error range, in degrees
                       100, // small error range timeout, in milliseconds
                       3,   // large error range, in degrees
                       500, // large error range timeout, in milliseconds
                       0    // maximum acceleration (slew)
    );

// create the chassis
lemlib::Chassis chassis(drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        sensors,
                        &throttle_curve, 
                        &steer_curve             // odometry sensors
);

//autons
void left(){
intakeMotor.move_velocity(-200);
scoremotor.move_velocity(-500);
chassis.moveToPoint(-5,19,2000);
chassis.moveToPoint(-7,21,2000,{.maxSpeed = 1000});
chassis.turnToHeading(225,2000);
chassis.moveToPoint(-29,0,2000);
chassis.turnToHeading(180,2000);
intakeMotor.move_velocity(-500);
loader.set_value(true);
chassis.waitUntilDone();
chassis.moveToPoint(-29,-11,1000);
chassis.moveToPoint(-29,-10,1000);
chassis.moveToPoint(-29,-11,1000);
pros::delay(1500);
chassis.moveToPoint(-27,30,2000, {.forwards = false}, true);
chassis.waitUntilDone();
intakeMotor.move_velocity(500);
pros::delay(200);
intakeMotor.move_velocity(-500);
loader.set_value(false);
chassis.waitUntilDone();

scoremotor.move_velocity(500);
pros::delay(2000);
intakeMotor.move_velocity(500);
pros::delay(200);
intakeMotor.move_velocity(-500);
pros::delay(2000);
intakeMotor.move_velocity(500);
pros::delay(200);
intakeMotor.move_velocity(-500);
}
void right(){
  intakeMotor.move_velocity(-200);
scoremotor.move_velocity(-500);
chassis.moveToPoint(5,18,2000);
chassis.turnToHeading(135,2000);
chassis.moveToPoint(32,7,2000);
loader.set_value(true);
chassis.turnToHeading(180,2000);
intakeMotor.move_velocity(-500);
chassis.moveToPoint(31,-12,1000);
pros::delay(1500);
chassis.moveToPoint(37,30,2000, {.forwards = false}, true);
loader.set_value(false);
chassis.waitUntilDone();

scoremotor.move_velocity(500);
}
void skills(){

}
rd::Selector selector({
    {"Left auton", &left,"",0},
    {"Right auton", &right, "", 220},
    {"Skills auton", &skills,"",100},
});
// Create robodash console
rd::Console console;
// initialize function. Runs on program startup
void initialize() {
  clamp.set_value(false);
  chassis.setPose(0,0,0);
  intakeMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  scoremotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
  chassis.calibrate();     // calibrate sensors
  // print position to brain screen
  
	selector.on_select([](std::optional<rd::Selector::routine_t> routine) {
		if (routine == std::nullopt) {
			std::cout << "No routine selected" << std::endl;
		} else {
			std::cout << "Selected Routine: " << routine.value().name << std::endl;
		}
	});

}



void autonomous() {
selector.run_auton();
}


void opcontrol() {
  // loop forever
  while (true) {
    // get left y and right x positions
    int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
    bool intake = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    bool outake = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2);
    bool descore = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);
    bool dr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
  
    bool score = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    bool reversescore = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);

    //intake stuff
    if (intake) {
      intakeMotor.move_velocity(-500);
      scoremotor.move_velocity(-450);
    } else if (outake) {
      intakeMotor.move_velocity(500); 
    } else if (score) {
      scoremotor.move_velocity(500);
      intakeMotor.move_velocity(-500);
    }else if (reversescore){ 
      scoremotor.move_velocity(-500);
    }else {
      intakeMotor.move_velocity(0);
      scoremotor.move_velocity(0);
    }
// Clamp A (Right button)
static bool lastRightPressed = false;
bool currentRightPress = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);

if (currentRightPress && !lastRightPressed) {
    clampState = !clampState;
    clamp.set_value(clampState);
}
lastRightPressed = currentRightPress;


// Clamp B (Y button)
static bool lastYPressed = false;
bool currentYPress = controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y);

if (currentYPress && !lastYPressed) {
    clampdescore = !clampdescore;
    des.set_value(clampdescore);
}
lastYPressed = currentYPress;


// Clamp C (A button)
static bool lastAPressed = false;
bool currentAPress = controller.get_digital(pros::E_CONTROLLER_DIGITAL_A);

if (currentAPress && !lastAPressed) {
    clamploader = !clamploader;
    loader.set_value(clamploader);
}
lastAPressed = currentAPress;

    // move the robot
    chassis.arcade(leftY,rightX, false, 0.6);

 




    // delay to save resources
    pros::delay(25);


  }
}
