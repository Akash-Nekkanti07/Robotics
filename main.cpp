#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/chassis.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/motors.hpp"

// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);
int i;
// motor groups
pros::MotorGroup leftMotors({-1, 2, -3},pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({4, -5, 6}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// Inertial Sensor on port 10
pros::Imu imu(14);
//Motors
pros::Motor Intake(-7);
pros::Motor Score(-9);
//Pneumatics
pros::adi::Pneumatics Matchloader('B', false);
pros::adi::Pneumatics Midgoal('C', false);
pros::adi::Pneumatics Descore('G', false);
pros::adi::Pneumatics Park('H', false);
// tracking wheels
// horizontal tracking wheel encoder. Rotation sensor, port 20, not reversed
pros::Rotation horizontalEnc(-12);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(13);
// horizontal tracking wheel. 2.75" diameter, 5.75" offset, back of the robot (negative)
lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, 2.0);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, 0.0);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              11.625, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              480, // drivetrain rpm is 360
                              4 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(14, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            70, // derivative gain (kD)
                                            .25, // anti windup 
                                            .5, // small error range, in inches
                                            200, // small error range timeout, in milliseconds
                                            1, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            0 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(5.5, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             50, // derivative gain (kD)
                                             1.5, // anti windup
                                             0.5, // small error range, in degrees
                                             200, // small error range timeout, in milliseconds
                                             1, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            &horizontal, // horizontal tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread to for brain screen and position logging
    pros::Task screenTask([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
             pros::lcd::print(6, "hello"); 
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * This is an example autonomous routine which demonstrates a lot of the features LemLib has to offer
 */
void autonomous() {
    chassis.setPose(0,0,0);
    //chassis.turnToHeading(-90, 9999);
    //Skills Auton Consistent, Setup: Right side of park, right back of robot on black corner piece of park.
    /*
    Matchloader.extend();
    Intake.move(127);
    chassis.moveToPose(0,32.25, 90, 2500, {.maxSpeed = 60}, false);
     for (i = 1; i<4; i++) {
    chassis.moveToPoint(17, chassis.getPose().y, 1000, {.maxSpeed = 60}, false);
    chassis.moveToPoint(chassis.getPose().x-1.25,chassis.getPose().y,2000,{.forwards = false, .maxSpeed = 80},true);
    pros::delay(500);
    } 
    //Matchloads First Matchloader
    chassis.moveToPose(-21, 33, 90, 1500, {.forwards = false, .maxSpeed = 100}, false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y, 1000, {}, false);
    //Lined up at High Goal Right
    //Score.move(127);
    //Intake.move(-127);
    //pros::delay(250);
    //Intake.move(127);
    //Score.move(-127);
    //pros::delay(250);
    //Score.move(127);
    Score.move(127);
    Intake.move(127);
    while (Intake.get_voltage() < 15 and Intake.get_voltage() > -1 and Score.get_voltage() < 15 or Score.get_voltage() > -1) {
        Intake.move(-127);
        Score.move(-127);
        pros::delay(250);
        Intake.move(127);
        Score.move(127);
    }
    chassis.turnToHeading(90, 1000,{},false);
    pros::delay(2500);
    Score.move(0);
    for (i = 1; i<4; i++) {
    chassis.moveToPoint(17, chassis.getPose().y, 1000, {.maxSpeed = 60}, false);
    chassis.moveToPoint(chassis.getPose().x-1.25,chassis.getPose().y,2000,{.forwards = false, .maxSpeed = 80},true);
    pros::delay(500);
    } 
    chassis.moveToPose(-21, 33, 90, 1500, {.forwards = false, .maxSpeed = 100}, false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y, 1000, {}, false);
    //Lined up at High Goal Right
    Score.move(127);
    Intake.move(127);
    while (Intake.get_voltage() < 15 and Intake.get_voltage() > -1 and Score.get_voltage() < 15 or Score.get_voltage() > -1) {
        Intake.move(-127);
        Score.move(-127);
        pros::delay(250);
        Intake.move(127);
        Score.move(127);
    }
    Matchloader.retract();
    pros::delay(2500);
    Score.move(0);
    Intake.move(0);
    chassis.moveToPoint(-10, 33, 1000, {}, false);
    chassis.moveToPose(-5, 0, 180, 1500, {}, false);
    chassis.moveToPoint(-5, -36, 3000, {.maxSpeed = 70}, false);
    Matchloader.extend();
    chassis.moveToPose(3, -66, 90, 2500, {.maxSpeed = 60}, false);
    //chassis.moveToPose(3, -65, 90, 2500, {.maxSpeed = 60}, false);
    Intake.move(127);
     for (i = 1; i<4; i++) {
    chassis.moveToPoint(19, chassis.getPose().y, 1000, {.maxSpeed = 60}, false);
    chassis.moveToPoint(chassis.getPose().x-1.25,chassis.getPose().y,2000,{.forwards = false, .maxSpeed = 80},true);
    pros::delay(500);
    } 
    //Matchloads Second Matchloader
    chassis.moveToPose(-21, chassis.getPose().y, 90, 1000, {.forwards = false, .maxSpeed = 100}, false);
    Score.move(127);
    Intake.move(127);
    while (Intake.get_voltage() < 15 and Intake.get_voltage() > -1 and Score.get_voltage() < 15 or Score.get_voltage() > -1) {
        Intake.move(-127);
        Score.move(-127);
        pros::delay(250);
        Intake.move(127);
        Score.move(127);
    }
    chassis.turnToHeading(90, 1000,{},false);
    pros::delay(2500);
    Score.move(0);
    for (i = 1; i<4; i++) {
    chassis.moveToPoint(19, chassis.getPose().y, 1000, {.maxSpeed = 60}, false);
    chassis.moveToPoint(chassis.getPose().x-1.25,chassis.getPose().y,2000,{.forwards = false, .maxSpeed = 80},true);
    pros::delay(500);
    } 
    chassis.moveToPose(-21, chassis.getPose().y, 90, 1500, {.forwards = false, .maxSpeed = 100}, false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y, 1000, {}, false);
    Score.move(127);
    Intake.move(127);
    while (Intake.get_voltage() < 15 and Intake.get_voltage() > -1 and Score.get_voltage() < 15 or Score.get_voltage() > -1) {
        Intake.move(-127);
        Score.move(-127);
        pros::delay(250);
        Intake.move(127);
        Score.move(127);
    }
    //Lined up at High Goal Right
    Matchloader.retract();
    pros::delay(2500);
    chassis.setPose(0,0,0);
    Intake.move(127);
    Score.move(0);
    chassis.moveToPoint(0, 10, 1000, {}, false);
    chassis.moveToPose(-49, 12, 0, 4000, {.maxSpeed = 127}, false);
    //chassis.moveToPose(-50, 12, 0, 4000, {.maxSpeed = 127}, false);
    //pros::delay(500);
    chassis.moveToPoint(-49, 30, 5000, {}, false);
    //chassis.moveToPoint(-50, 30, 5000, {}, false);
    */
    /*
    chassis.turnToHeading(-125, 750, {}, false);
    chassis.moveToPoint(-17, 1, 1000, {.maxSpeed = 127}, false);
    Matchloader.extend();
    pros::delay(750);
    chassis.moveToPoint(-30, -10, 1000, {},false);
    chassis.turnToHeading(310, 750, {}, false);
    chassis.moveToPose(-36, -16, -310,2000,{.forwards = false}, false);
    Score.move(80);
    Midgoal.extend();
    Matchloader.retract();
    pros::delay(2000);
    Score.move(0);
    Intake.move(0);
    */
    /*
    0,10,0
    turn to -125
    -15,2.5
    matchloader
    -30,-10,-130
    turn to -310
    -38.5,-15.5,-310
    -47,22,0
    -47,30
    */
    
    
    //Skill Auton Risky, Setup: Right side of park, right back of robot on black corner piece of park.
    /*
    Matchloader.extend();
    Intake.move(127);
    chassis.moveToPose(4,32.25, 90, 2000, {.maxSpeed = 127}, false);
    chassis.moveToPoint(13,chassis.getPose().y,1500,{.maxSpeed = 60},false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y,2000,{.forwards = false, .maxSpeed = 80},true);
    pros::delay(3000);
    //Matchloads First Matchloader
    //chassis.moveToPoint(-8, chassis.getPose().y,1500, {.forwards = false}, false);
    //chassis.turnToHeading(140, 500);
    //Intake.move(0);
    Descore.extend();
    chassis.moveToPoint(5,chassis.getPose().y,2000,{.maxSpeed = 80},false);
    chassis.moveToPose(-22, 47,90, 1000, {.forwards = false}, false);
    chassis.turnToHeading(90, 500);
    //chassis.moveToPoint(-60, 47, 1500, {.forwards = false}, false);
    chassis.moveToPoint(-70, 42, 3000, {.forwards = false,}, false);
     Matchloader.retract();
    //chassis.turnToHeading(80, 500);
    chassis.moveToPoint(-106, 40, 1000, {.forwards = false}, false);
    chassis.moveToPose(-80, 25, 270, 2000, {.forwards = false, .maxSpeed = 80}, false);
    chassis.moveToPoint(-74, 25, 750, {.forwards = false, .maxSpeed = 80}, false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y, 1000, {}, false);
    //Lined up at High Goal Right
    Score.move(-127);
    Intake.move(-127);
    pros::delay(250);
    Intake.move(127);
    Score.move(127);
    Matchloader.retract();
    chassis.turnToHeading(270, 1000,{},false);
    pros::delay(3000);
    Score.move(0);
    //chassis.turnToHeading(263, 500);
    Matchloader.extend();
    chassis.moveToPoint(-96, chassis.getPose().y, 3500, {.maxSpeed = 127},false);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-107.5, chassis.getPose().y, 1000, {.maxSpeed = 127},false);
    pros::delay(3000);
    //Matchloads Right far
    chassis.moveToPoint(-74, 25, 1500, {.forwards = false}, false);
    chassis.moveToPoint(chassis.getPose().x-1,chassis.getPose().y, 1000, {}, false);
    Score.move(-127);
    Intake.move(-127);
    pros::delay(250);
    Intake.move(127);
    Score.move(127);
    Matchloader.retract();
    chassis.turnToHeading(270, 1000,{},false);
    pros::delay(3000);
    Score.move(0);
    */
    /*chassis.moveToPoint(chassis.getPose().x - 6, 28.5, 1000, {}, false);
    chassis.moveToPose(-92, 10, -180, 1500, {}, false);
    chassis.moveToPoint(chassis.getPose().x, -40, 2000, {.maxSpeed = 80}, false);
    Matchloader.extend();
    chassis.moveToPose(-102.5, -70, -90, 1500, {}, false);
    chassis.moveToPoint(-114, -69, 1000, {}, false);
    chassis.moveToPoint(chassis.getPose().x+.5,chassis.getPose().y, 1000, {}, false);
    pros::delay(2500);
    chassis.moveToPoint(-95,chassis.getPose().y, 1500, {.forwards = false}, false);
    chassis.turnToHeading(-40, 500);
    chassis.moveToPoint(-76, -83, 1000 , {.forwards = false}, false);
    */
    //chassis.turnToHeading(float theta, int timeout)
    //Scores High Goal Right Again
    Intake.move(0);
    //chassis.moveToPoint(-107, 30.09, 1000, {},false);
    /*
    pros::delay(2000);
    chassis.moveToPose(-78, chassis.getPose().y,270, 1000, {.forwards = false}, false);
    Score.move(127);
    Intake.move(-127);
    pros::delay(250);
    Intake.move(127);
    pros::delay(3000);
    Score.move(0);
    chassis.moveToPoint(-91, 31.5, 1000,{},false);
    chassis.turnToHeading(180, 500);
    chassis.moveToPoint(-88.5, -55.5, 3000,{.maxSpeed = 80}, false);
    chassis.moveToPose(-97,-64,270,2000,{},false);
    chassis.moveToPose(-109,-64,270,2000,{},false);
    */
    /*

    Matchloader.extend();
    Intake.move(127);
    chassis.moveToPoint(0, 5, 1000);
    chassis.moveToPose(3,31.5,-90,2000,{},false);
    chassis.moveToPoint(-8.5,chassis.getPose().y,1500,{},false);
    chassis.moveToPoint(-12,chassis.getPose().y,1000,{});
    pros::delay(2000);
    chassis.moveToPoint(6, chassis.getPose().y, 1000, {.forwards = false}, false);
    chassis.turnToHeading(-180, 1000, {.maxSpeed = 80}, false);
    Matchloader.retract();
    chassis.moveToPose(1.5, 0.5, -180, 1500, {}, false);
    Matchloader.extend();
    chassis.moveToPoint(chassis.getPose().x,-66,2000, {},false);
    chassis.turnToHeading(-90,1000, {},false);
    chassis.moveToPoint(17.8,-69, 1500, {.forwards = false}, false);
    Score.move(127);
    Intake.move(-127);
    Intake.move(127);
    pros::delay(3000);
    Score.move(0);
    chassis.moveToPoint(-11,-68,1500,{},false);
    chassis.moveToPoint(-14,-68,1500,{},false);
    pros::delay(1500);
    chassis.moveToPoint(17.8,-68, 1500, {.forwards = false}, false);
    Score.move(127);

    //chassis.moveToPoint(float x, float y, int timeout)
    //Score.move(127);
    //Intake.move(-127);
    //pros::delay(200);
    //Intake.move(127);
    */

	//Auton R, 7 blocks long goal Left side. Setup, Right side of the Park area,
    /*
    chassis.setPose(0, 0, 0);
	chassis.moveToPoint(0,13, 1000, {}, false);
	chassis.turnToHeading(40, 1000, {}, false);
	Intake.move(127);
    chassis.moveToPoint(2, 18, 1000, {}, false);
    Matchloader.extend();
	chassis.moveToPoint(9,30, 6000, {.maxSpeed = 120}, false);
	chassis.turnToHeading(150, 1000, {}, false);
	chassis.moveToPoint(34,6, 3000, {.maxSpeed = 120}, false);
	Matchloader.extend();
	chassis.turnToHeading(180,1000,{},false);
	chassis.moveToPose(chassis.getPose().x,-7, 180,1500,{},false);
	pros::delay(500);
    chassis.moveToPose(chassis.getPose().x,-6, 180,1500,{},false);
	pros::delay(750);
    chassis.moveToPoint(chassis.getPose().x, 27, 1500, {.forwards = false}, false);
	chassis.moveToPoint(chassis.getPose().x,chassis.getPose().y-0.36, 1500, {}, false);
    Score.move(127);
	Intake.move(-127);
	pros::delay(300);
	Intake.move(127);
    */
	//Auton L-Mid, 6 + 1, Left, Front of park, backwards.
	
	chassis.moveToPoint(0, -33,  2000, {.forwards = false}, false);
    Intake.move(127);
	Score.move(64);
    Midgoal.extend();
	pros::delay(500);
    Midgoal.retract();
	chassis.moveToPoint(0, -30, 1000, {}, false);
	chassis.turnToHeading(75, 500, {.maxSpeed = 90}, false);
	Intake.move(127);
	Score.move(0); 
    chassis.moveToPoint(6, -26, 700, {.maxSpeed = 50},false);
    Matchloader.extend();
    chassis.moveToPoint(15, -25, 3000, {.maxSpeed = 35}, false);
    chassis.turnToHeading(45, 500, {}, false);
    chassis.moveToPoint(29, -10, 1000, {}, false);
	chassis.moveToPose(42, 2, 0, 2000, {.maxSpeed = 80}, false);
	chassis.turnToHeading(0, 1000, {}, false);
	Matchloader.extend();
	chassis.moveToPose(chassis.getPose().x, chassis.getPose().y+13, 0, 1500, {.maxSpeed = 120}, false);
	pros::delay(1250);
	chassis.moveToPoint(chassis.getPose().x, -17.75, 1000, {.forwards = false}, false);
	chassis.moveToPoint(chassis.getPose().x, chassis.getPose().y+.5, 1000, {}, false);
    Intake.move(-127);
    pros::delay(250);
    Intake.move(127);
    Score.move(127);
    

	//Auton L-Matchloader: First AWP Long goal, High Mid, other Long goal. Back right of robot aligned with edge of right black corner on Park.
    /*
    Matchloader.extend();
    Intake.move(127);
    chassis.moveToPose(-4,31, -90, 2000, {.maxSpeed = 127}, false);
    chassis.moveToPoint(-13,chassis.getPose().y,1500,{.maxSpeed = 80},true);
    pros::delay(500);
    chassis.moveToPoint(-11,chassis.getPose().y,1500,{.maxSpeed = 80},true);
    pros::delay(1000);
    chassis.moveToPoint(20, chassis.getPose().y,1500, {.forwards = false}, false);
    Score.move(127);
    pros::delay(2000);
    Score.move(0);
    Matchloader.retract();
    chassis.moveToPoint(6, chassis.getPose().y,1500, {}, false);
    chassis.moveToPoint(16,17, 1500, {.maxSpeed = 100}, false);
    Matchloader.extend();
    chassis.moveToPose(30.5,2,135, 2000, {.maxSpeed = 80}, false);
    chassis.turnToHeading(-400,500);
    chassis.moveToPose(40,-8, -400, 1000, {.forwards = false}, false);
    pros::delay(500);
    Score.move(80);
    Midgoal.extend();
    pros::delay(1000);
    Score.move(100);
    */

    
    //Auton Dont use,  Back left of robot aligned with edge of black corner on Park.
    /*
	Intake.move(127);
    chassis.moveToPose(28, 6.5, 135, 2000, {.maxSpeed = 90}, false);
    chassis.moveToPoint(40, -4.5, 1000, {}, false);
    Intake.move(-127);
    pros::delay(600);
    Intake.move(110);
    chassis.moveToPoint(25, 8, 2000, {.forwards = false}, false);
    chassis.moveToPose(30, -36, 180, 1000, {}, false);
    Matchloader.extend();
    chassis.moveToPose(30, -40, 180, 2000, {.maxSpeed = 127}, false);
    chassis.turnToHeading(-125, 500);
    chassis.moveToPoint(43, -29, 1000, {.forwards = false}, false);
    Midgoal.extend();
    Score.move(110);
    pros::delay(500);
    Score.move(0);
    Midgoal.retract();
    chassis.moveToPoint(5.7,-70,1500, {},false);
    //Matchloader.extend();
    //chassis.turnToHeading(270, 750, {}, false);
    //chassis.moveToPoint(-5, chassis.getPose().y, 1000, {});
    chassis.moveToPose(29,chassis.getPose().y, 270, 1000, {.forwards = false}, false);
    Score.move(127);
    pros::delay(2500);
    chassis.moveToPoint(-3,chassis.getPose().y,1500,{},false);
    Score.move(0);
    */

    //Score.move(0);
    //Midgoal.extend();
    //chassis.moveToPose(7, -66, 270, 1500);
    //chassis.moveToPoint(16.5, -66, 1000, {.forwards = false});
    //Score.move(127);
    
}

/**
 * Runs in driver control
 */
bool matchloaderToggle = false;
bool descoreToggle = false;
bool midgoalToggle = true;
bool parkToggle = true;
void opcontrol() {
double speed_limit = 0.95;
    // loop forever
    while (true) {
        // get left y and right x positions
        int leftX = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_X)*speed_limit;
        int rightY = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y)*speed_limit;
        // move the robot
        chassis.arcade(rightY, leftX);
        if (controller.get_digital(DIGITAL_R1)){
            Intake.move(127);    
        }
        if (controller.get_digital(DIGITAL_R2)){
            Intake.move(127); 
            Score.move(127);   
        }
        if (controller.get_digital(DIGITAL_L1)){
            Intake.move(-127);
            Score.move(-127);    
        }
        if (controller.get_digital(DIGITAL_X)){
            Intake.move(0);
            Score.move(0);
        }
        if (controller.get_digital(DIGITAL_L2)){
            if(descoreToggle == false){
                Descore.extend();
                pros::delay(250);
                descoreToggle = true;
            }else{
                Descore.retract();
                pros::delay(250);
                descoreToggle = false;
                }
        }
        
        if (controller.get_digital(DIGITAL_DOWN)){
            if(matchloaderToggle == false){
                Matchloader.extend();
                pros::delay(250);
                matchloaderToggle = true;
            }else{
                Matchloader.retract();
                pros::delay(250);
                matchloaderToggle = false;
                }
        }
        if (controller.get_digital(DIGITAL_A)){
            if(midgoalToggle == true){
                Midgoal.extend();
                Score.move(75);
                pros::delay(250);
                midgoalToggle = false;
            }else{
                Midgoal.retract();
                pros::delay(250);
                midgoalToggle = true;
                }
        }
        if (controller.get_digital(DIGITAL_UP)){
            if(parkToggle == true){
                Park.extend();
                pros::delay(250);
                parkToggle = false;
            }else{
                Park.retract();
                pros::delay(250);
                parkToggle = true;
                }
        }
        // delay to save resources
        pros::delay(25);
    }
}