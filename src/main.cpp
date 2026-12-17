#include "main.h"

//ASSET(path_txt); //means path.txt

// --- Motors ---
// Standard PROS motor groups. (Negative ports reverse the motor)
MotorGroup leftMotors({1, 9});
MotorGroup rightMotors({-2, -10});

MotorGroup intakeMotors ({-8,3});
Motor intakeLiftMotor (-5);
Motor trayLiftMotor (7);

AIVision ai_vision(20);

AIVision::Color color_purple ={
    .id = 1,
    .red = 91,
    .green = 42,
    .blue = 122,
    .hue_range = 40.0,
    .saturation_range = 1.0 
};

AIVision::Color color_green ={
    .id = 2,
    .red = 31,
    .green = 148,
    .blue = 82,
    .hue_range = 40.0,
    .saturation_range = 0.34
};

AIVision::Color color_orange ={
    .id = 3,
    .red = 242,
    .green = 118,
    .blue = 132,
    .hue_range = 13.0,
    .saturation_range = 0.23
};
    

//--- Import the Path File ---
// This tells PROS to look in the s tatic folder and grab our file
//ASSET(path_txt);


// --- Drivetrain Configuration ---
Drivetrain drivetrain(&leftMotors, // left motor group
                      &rightMotors, // right motor group
                      12.0, // track width (12 inches)
                      Omniwheel::NEW_4, // using new 4" omnis
                      200, // drivetrain rpm
                      2); // horizontal drift (2 is standard for normal drive)

// --- Odometry Sensors ---
Imu imu(11); 
OdomSensors sensors(nullptr, // vertical tracking wheel 1
                    nullptr, // vertical tracking wheel 2
                    nullptr, // horizontal tracking wheel 1
                    nullptr, // horizontal tracking wheel 2
                    &imu); // inertial sensor

// --- PID Controllers ---
// Placeholder values - you will need to tune these!
//ControllerSettings (kP, kI, kD, windup, smallError, smallErrorTime, largeError, largeErrorTime, slew);
ControllerSettings lateral_controller(10, 0, 3, 3, 1, 100, 3, 500, 20);
ControllerSettings angular_controller(2, 0, 10, 3, 1, 100, 3, 500, 0);

// --- Initialize Chassis ---
Chassis chassis(drivetrain, lateral_controller, angular_controller, sensors);


/**
 * A callback function for LLEMU's center button.
 */
void on_center_button() {
    static bool pressed = false;
    pressed = !pressed;
    if (pressed) {
        lcd::set_text(2, "I was pressed!");
    } else {
        lcd::clear_line(2);
    }
}

/**
 * Runs initialization code.
 */
void initialize() {
    lcd::initialize();
    lcd::set_text(1, "Hello BH Student!");
    lcd::register_btn1_cb(on_center_button);

    //Encoder Limits
    intakeLiftMotor.tare_position();
    trayLiftMotor.tare_position();
    //SetBrakes
    intakeLiftMotor.set_brake_mode(pros:: E_MOTOR_BRAKE_HOLD);
    trayLiftMotor.set_brake_mode (pros:: E_MOTOR_BRAKE_BRAKE);

    //---Encoder Calibration---
    intakeLiftMotor.tare_position();
    trayLiftMotor.tare_position();

    //Set brake modes so they hold position
    intakeLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
    trayLiftMotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

    // Calibrate the chassis (calibrates the IMU and starts odometry)
    chassis.calibrate(); 

    ai_vision.set_color(color_purple);
    ai_vision.set_color(color_green);
    ai_vision.set_color(color_orange);

    ai_vision.enable_detection_types(pros::AivisionModeType::colors);

}

void disabled() {}

void competition_initialize() {}

void autonomous() {}

void follow_path (){
    // 1. Set Start Position
    // The X, Y, and Heading must exactly match the start of your JerryIO path!
    chassis.setPose(0, 0, 0);

    //2. Follow the Path
    //Parameters: (Asset Name, Lookahead Distance, Timeout in milliseconds)
    //chassis.follow(path_txt, 5, 3000);

    //3. Wait for Completion
    //This prevents the robot from skipping to the next line of code before it finishes driving
    chassis.waitUntilDone();
}

/**
 * Runs the operator control code.
 */
void opcontrol() {
    // Thanks to PROS_USE_SIMPLE_NAMES, we can just say CONTROLLER_MASTER
    Controller master(CONTROLLER_MASTER);

    const double kP = 0.5;
    const int CENTER_FOV_X = 160;

    //Speed Limits
    const int INTAKE_SPEED = 127;
    const int ARM_UP_SPEED = 100;
    const int ARM_DOWN_SPEED = 70;
    const int TRAY_OUT_SPEED = 50;
    const int TRAY_IN_SPEED = 70;



    // Encoder Limits (Hard Stops)
    const double LIFT_MAX_POS = 3000.0;
    const double TRAY_MAX_POS = 1750.0;

    while (true) { 

        auto objects = ai_vision.get_all_objects();
        bool found_purple = false;
        double target_x = 0;
        
        for (auto &obj : objects) {
            if (obj.id == 1){
               target_x = obj.object.color.xoffset + (obj.object.color.width / 2.0);

               pros::lcd::print(1,"ID:%d CenterX:%.1f",
                    obj.id, 
                    target_x
                );
                found_purple = true;
                //do purple cube stuff
                // Reset starting position
                    chassis.setPose(0, 0, 0);

                 // STAGE 1: RAISE INTAKE ARMS FIRST
                intakeLiftMotor.move(-100);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);
                intakeMotors.move(INTAKE_SPEED);
                pros::delay(2000);
                intakeMotors.brake();
                pros::delay(300);
                // STAGE 2: DRIVE FORWARD TO CUBE
                chassis.arcade(50,0);
                pros::delay(2000);
                chassis.arcade(0,0);
                pros::delay(300);
                // STAGE 3: LOWER INTAKE ARMS
                intakeLiftMotor.move(-200);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);

                chassis.arcade(10,-90); //stop the robot
                break;
            }else if(obj.id == 2){
                pros::lcd::print(1,"ID:%d CenterX:%.1f",
                    obj.id, 
                    obj.object.color.xoffset + (obj.object.color.width / 2.0)
                );
                //do green cube stuff
                // Reset starting position
                    chassis.setPose(0, 0, 0);

                 // STAGE 1: RAISE INTAKE ARMS FIRST
                intakeLiftMotor.move(-100);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);
                intakeMotors.move(INTAKE_SPEED);
                pros::delay(2000);
                intakeMotors.brake();
                pros::delay(300);
                // STAGE 2: DRIVE FORWARD TO CUBE
                chassis.arcade(50,0);
                pros::delay(2000);
                chassis.arcade(0,0);
                pros::delay(300);
                // STAGE 3: LOWER INTAKE ARMS
                intakeLiftMotor.move(-200);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);

                chassis.arcade(20,45); //stop the robot
                break;
            }else if(obj.id == 3){
                pros::lcd::print(1,"ID:%d CenterX:%.1f",
                    obj.id, 
                    obj.object.color.xoffset + (obj.object.color.width / 2.0)
                );
                //do orange cube stuff
                // Reset starting position
                    chassis.setPose(0, 0, 0);

                 // STAGE 1: RAISE INTAKE ARMS FIRST
                intakeLiftMotor.move(-100);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);
                intakeMotors.move(INTAKE_SPEED);
                pros::delay(2000);
                intakeMotors.brake();
                pros::delay(300);
                // STAGE 2: DRIVE FORWARD TO CUBE
                chassis.arcade(50,0);
                pros::delay(2000);
                chassis.arcade(0,0);
                pros::delay(300);
                // STAGE 3: LOWER INTAKE ARMS
                intakeLiftMotor.move(-200);
                pros::delay(2000);
                intakeLiftMotor.brake();
                pros::delay(300);

                chassis.arcade(15,140); //stop the robot
                break; 
            }
        }

        if (!found_purple){
            pros::lcd::print(1, "No Purple Cube Detected!");
        }

        //Turn robot to center on the purple object 
        if (master.get_digital(DIGITAL_LEFT) && found_purple ){
            double error = CENTER_FOV_X - target_x;
            int turn_speed = 0;

            //get center but within 15 pixels
            if(std::abs(error) > 15){
                turn_speed = error * kP;
            }
            
            chassis.arcade(0,-turn_speed);
        } else {
            int throttle = master.get_analog(ANALOG_LEFT_Y);
            int turn = master.get_analog(ANALOG_RIGHT_X);

            chassis.arcade(throttle, turn);
        }
        
        
          // --- 2. Drivetrain (Curvature) ---
    /*    int throttle = master.get_analog(ANALOG_LEFT_Y);
          int turn = master.get_analog(ANALOG_RIGHT_X);
          chassis.curvature(throttle, turn);

          // --- 3. Intake Control ---
          if (master.get_digital(DIGITAL_R2)) {
              intakeMotors.move(INTAKE_SPEED);
          } else if (master.get_digital(DIGITAL_L2)) {
              intakeMotors.move(-INTAKE_SPEED);
          } else {
              intakeMotors.brake();
          }

        // --- Follow Predefined Path ---
        if (master.get_digital_new_press(DIGITAL_X)) {
            follow_path();
            //chassis.moveToPoint(0,24,2000);
            //chassis.turnToHeading(90,2000);
        }

        // --- Get Current Positions ---
        double currentLiftPos = intakeLiftMotor.get_position();
        double currentTrayPos = trayLiftMotor.get_position();

        // --- 4. Main Lift Arm Control with Limits --- 
        if (master.get_digital(DIGITAL_R1) && currentLiftPos < LIFT_MAX_POS) {
            intakeLiftMotor.move(ARM_UP_SPEED);
        } else if (master.get_digital(DIGITAL_L1) && currentLiftPos > 0) {
            intakeLiftMotor.move(ARM_DOWN_SPEED);
        } else {
            intakeLiftMotor.brake();
        }

        // --- 5. Tray Linear Lift Control with Limits ---
        if (master.get_digital(DIGITAL_UP) && currentTrayPos < TRAY_MAX_POS) {
            trayLiftMotor.move(TRAY_OUT_SPEED);
        } else if (master.get_digital(DIGITAL_DOWN) && currentTrayPos > 0) {
            trayLiftMotor.move(TRAY_IN_SPEED);
        } else {
            trayLiftMotor.brake();
        }
        

        //Lift Arm
        if (master.get_digital(DIGITAL_R1) && currentLiftPos < LIFT_MAX_POS){
            intakeLiftMotor.move(ARM_UP_SPEED);
        }else if (master.get_digital(DIGITAL_L1) && currentLiftPos > 0){
            intakeLiftMotor.move(ARM_DOWN_SPEED);
        }else {
            intakeLiftMotor.brake();
        }

        //Tray Motor
        if (master.get_digital(DIGITAL_UP) && currentTrayPos < TRAY_MAX_POS){
            trayLiftMotor.move(TRAY_OUT_SPEED);
        }else if (master.get_digital(DIGITAL_DOWN) && currentTrayPos > 0){
            trayLiftMotor.move(TRAY_IN_SPEED);
        }else {
            trayLiftMotor.brake();
        }*/

        delay(100); 
    }
}


    
