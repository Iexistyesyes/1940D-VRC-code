    #include "main.h"
    #include "lemlib/api.hpp"
    #include "autonSelector.hpp"
    #include "settings.hpp"
    #include "underglow.hpp"
    #include "pros/optical.hpp"
    #include <cmath>
    //merged auton test branch
    /**
     * A callback function for LLEMU's center button.
     *
     * When this callback is fired, it will toggle line 2 of the LCD text between
     * "I was pressed!" and nothing.
     */
    int autonSelected = 0;
    // INITIALISATION DO NOT TOUCH
    pros::MotorGroup left_motors({-1,3,2}, pros::MotorGearset::blue); // left motors on ports 2, 3
    pros::MotorGroup right_motors({8, -10, -9}, pros::MotorGearset::blue); // right motors on ports 9, 10
    lemlib::Drivetrain drivetrain(&left_motors, // left motor group
                                &right_motors, // right motor group
                                12.7, // 12.7 inch track width
                                lemlib::Omniwheel::NEW_275, //new 3.25" omnisx
                                450, // drivetrain rpm is 360
                                2 // horizontal drift is 2 (for now)
    );
    pros::Imu imu(4);
    pros::Rotation vertical_encoder(13);
    // pros::Rotation horizontal_encoder(14);
    // lemlib::TrackingWheel horizontal_tracking_wheel(&horizontal_encoder, lemlib::Omniwheel::NEW_2, 0.75); // horizontal tracking wheel, 2.
    lemlib::TrackingWheel vertical_tracking_wheel(&vertical_encoder, lemlib::Omniwheel::NEW_2, 0);
    lemlib::OdomSensors sensors(&vertical_tracking_wheel, // vertical tracking wheel 1, set to null
                                nullptr, // vertical tracking wheel 2, set to nullptr as we are using IMEs
                                // &horizontal_tracking_wheel, // horizontal tracking wheel 1
                                nullptr,
                                nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                                &imu // inertial sensor
    );
    // lateral PID controller
    lemlib::ControllerSettings lateral_controller(6.4, // proportional gain (kP)
                                                0, // integral gain (kI)
                                                2, // derivative gain (kD)
                                                3, // anti windup
                                                1, // small error range, in inches
                                                100, // small error range timeout, in milliseconds
                                                3, // large error range, in inches
                                                500, // large error range timeout, in milliseconds
                                                4 // maximum acceleration (slew)
    );

    // angular PID controller
    lemlib::ControllerSettings angular_controller(4, // proportional gain (kP)
                                                0, // integral gain (kI)
                                                2, // derivative gain (kD)
                                                3, // anti windup
                                                1, // small error range, in degrees
                                                100, // small error range timeout, in milliseconds
                                                3, // large error range, in degrees
                                                500, // large error range timeout, in milliseconds
                                                4 // maximum acceleration (slew)
    );
    // create the chassis
    lemlib::Chassis chassis(drivetrain, // drivetrain settings
                            lateral_controller, // lateral PID settings
                            angular_controller, // angular PID settings
                            sensors // odometry sensors
    );
    pros::Controller controller(pros::E_CONTROLLER_MASTER);
    pros::MotorGroup Cascade({11, -20}, pros::MotorGearset::blue); // cascade motors on ports 1, 8
    pros::Motor Claw({19}, pros::MotorGearset::green);
    pros::Optical opticalSensor(6);
    pros::Motor Togglemotor(18, pros::v5::MotorGears::green, pros::v5::MotorEncoderUnits::degrees);
    pros::adi::Pneumatics ToggleSolenoid('A', false);
    int toggleBlock = 0;
    int autonRunning = 0;
    int autonFinished = 0;
    int drivething = 0;
    // autons are defined further down, declared here so the selector can list them
    void Right_Quad();
    void Left_Quad();
    void Skills();
    void RightQuadNoStack();
    void pidTest();
    /**
     * Runs initialization code. This occurs as soon as the program is started.
     *
     * All other competition modes are blocked by initialize; it is recommended
     * to keep execution time for this mode under a few seconds.
     */
    void on_center_button() {
	    static bool pressed = false;
	    pressed = !pressed;
	    if (pressed) {
		    pros::lcd::set_text(2, "I was pressed!");
	    } else {
	    	pros::lcd::clear_line(2);
	    }
    }
    void on_right_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
    }
    void on_left_button() {
	static bool pressed = false;
	pressed = !pressed;
	if (pressed) {
		pros::lcd::set_text(2, "I was pressed!");
	} else {
		pros::lcd::clear_line(2);
	}
    }
void initialize() {
        left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);

    // 1. BUILD THE BRAIN SCREEN FIRST (replaces pros::lcd, don't use both)
    // Tabs: AUTON (pick the auton), STATS, ALLIANCE (red / blue), DISPLAY (picture shown during the match)
    // and LEDS (underglow animations).
    selector::init(
        // autons: 12 fit on a page, add more and page arrows show up
        {
            {"SKILLS", "Programming skills run. Starts at (0, 65) facing 270.", Skills},            
            {"RIGHT QUAD", "Right side quad. Starts at (0, 65) facing 0.", Right_Quad},
            {"LEFT QUAD", "Left side quad. Starts at (61.8, 9.1) facing -135.", Left_Quad},
            {"Right Quad No stack", "Same as right quad without the second pin and cup", RightQuadNoStack},
            {"PID TEST", "Drives 24 in forward with moveToPose for PID tuning.", pidTest},
            {"NONE", "Does nothing. Robot stays still.", nullptr},
        },
        // tiles on the STATS tab (up to 12)
        {
            selector::motorTemp("L DRIVE", left_motors),
            selector::motorTemp("R DRIVE", right_motors),
            selector::motorTemp("CASCADE", Cascade),
            selector::motorTemp("CLAW", Claw),
            selector::motorTemp("Auto-Toggle", Togglemotor),
            // selector::motorTemp("INTAKE", Intake),
            selector::battery(),
            {"X", [] { return (double)chassis.getPose().x; }, "%.1f"},
            {"Y", [] { return (double)chassis.getPose().y; }, "%.1f"},
            {"HEADING", [] { return (double)chassis.getPose().theta; }, "%.1f°"},
            {"CASC POS", [] { return Cascade.get_position(); }},
            {"CLAW POS", [] { return Claw.get_position(); }},
            // what the auto toggle's optical sensor sees. A red -- means it isn't answering on port 6
            {"OPT HUE", [] { return opticalSensor.get_hue(); }},
        });

    // underglow on 3-wire ports A and B (LED count + brightness are in include/underglow.hpp).
    // Numbers are positions in the list in src/underglowAnimations.cpp, changed on the brain's LEDS tab:
    // before / after the match = CHRISTMAS, during the match = LOGO YELLOW
    underglow::init(/*idle*/ 1, /*match*/ 0);

    // remember the picks above between runs (saved on the SD card, see include/settings.hpp).
    // The defaults above are only used the first time, or when there's no SD card
    settings::init();

    // 2. START THE SCREEN TASK
    // Prints the odom pose to the terminal and shows the alliance + auton pick on the controller.
    pros::Task screen_task([&]() {
        int lastAuton = -1;
        int lastAlliance = -1;
        while (true) {
            lemlib::Pose pose = chassis.getPose();
            (void)pose; // only used by the printfs below
            // printf("X: %f\n", pose.x); // x
            // printf("Y: %f\n", pose.y); // y
            // printf("Theta: %f\n", pose.theta); // heading

            // controller screen only updates when a pick changes (it's slow to write to)
            int auton = selector::selectedIndex();
            int alliance = selector::isRed() ? 0 : 1;
            if (auton != lastAuton || alliance != lastAlliance) {
                lastAuton = auton;
                lastAlliance = alliance;
                controller.print(0, 0, "%s %-12s", alliance == 0 ? "RED" : "BLU", selector::selectedName().c_str());
            }

            // Standard delay
            pros::delay(50);
        }
    });

    
    // 3. RUN CALIBRATION AFTER THE TASK STARTS
    // The robot will calibrate in the background while your UI is fully functional.
    chassis.calibrate(); 
    Cascade.set_zero_position(0);
    opticalSensor.set_led_pwm(100);
}
    /**
     * Runs while the robot is in the disabled state of Field Management System or
     * the VEX Competition Switch, following either autonomous or opcontrol. When
     * the robot is enabled, this task will exit.
     */
    void disabled() {
        //skills
        Claw.move_absolute(1000,127);
        //normal
        // Claw.move_absolute(0,127);
    }
    void MotionChainTest() {
        chassis.setPose(0, 0, 0);
    } 
    void RightQuadNoStack() {

    }
    void pidTest() {
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // turn to face heading 90 with a very long timeout
    chassis.turnToHeading(90, 10000);
    chassis.waitUntilDone();
    printf("X: %f\n", chassis.getPose().x); // x
    printf("Y: %f\n", chassis.getPose().y); // y
    printf("Theta: %f\n", chassis.getPose().theta); // heading
    }
    void Right_Quad() {
    
    }
    void Left_Quad() {
        chassis.setPose(60, 0, 0);
        Cascade.move_relative(450, 800);
        chassis.moveToPoint(60, 2.4, 2000);
        chassis.waitUntilDone();
        Togglemotor.move_relative(180, 2000);
        pros::delay(300);
        Togglemotor.tare_position();
        Togglemotor.move_absolute(180, 2000);
        pros::delay(300);
        Cascade.move_relative(600, 800);
        chassis.moveToPoint(60, 15, 2000);
        chassis.turnToHeading(90, 1000, {maxSpeed: 60});
        chassis.moveToPoint(79.5, 15, 1000);
        chassis.waitUntilDone();
        Cascade.move_relative(-400, 800);
        pros::delay(400);
        Claw.move_voltage(12000);
        pros::delay(400);
        chassis.moveToPoint(58, 15, 2000, {.forwards = false});
        chassis.waitUntilDone();
        Claw.brake();
        Cascade.move_relative(-500, 800);
        chassis.turnToHeading(45, 800, {.maxSpeed = 60});
        chassis.waitUntilDone();
        Claw.move_velocity(-12000);
        chassis.moveToPoint(80, 36, 5000, {.forwards = true, .maxSpeed = 40});
        chassis.waitUntilDone();
        pros::delay(600);
        Cascade.move_relative(1500, 800);
        chassis.turnToHeading(150, 900,{.maxSpeed = 60});
        chassis.waitUntilDone();
        chassis.moveToPoint(84, 20, 5000, {.forwards = true, .maxSpeed = 60});
        chassis.waitUntilDone();
        pros::delay(400);
        Cascade.move_relative(-1000, 300);
        pros::delay(400);
        Claw.move_voltage(12000);
    }
    void Skills() {
        chassis.setPose(60, 0, 0);
        Cascade.move_relative(450, 800);
        chassis.moveToPoint(60, 2.425, 2000);
        chassis.waitUntilDone();
        Togglemotor.move_relative(180, 2000);
        pros::delay(300);
        Togglemotor.tare_position();
        Togglemotor.move_absolute(180, 2000);
        pros::delay(300);
        Cascade.move_relative(575, 800);
        chassis.moveToPoint(60, 14, 2000);
        chassis.turnToHeading(88, 1500, {maxSpeed: 60});
        chassis.moveToPoint(78, 14, 1000);
        chassis.waitUntilDone();
        Cascade.move_relative(-600, 800);
        pros::delay(400);
        Claw.move_voltage(12000); // score pre load
        pros::delay(400);
        chassis.moveToPoint(57, 15, 2000, {.forwards = false});
        chassis.waitUntilDone();
        Claw.brake();
        Cascade.move_relative(-500, 800);
        chassis.turnToHeading(45, 800, {.maxSpeed = 60});
        chassis.waitUntilDone();
        Claw.move_velocity(-12000); // first cup and pin
        chassis.moveToPoint(81, 35, 5000, {.forwards = true, .maxSpeed = 40});
        chassis.waitUntilDone();
        pros::delay(600);
        Cascade.move_relative(1500, 800);
        chassis.turnToHeading(149, 900,{.maxSpeed = 60});
        chassis.waitUntilDone();
        chassis.moveToPoint(84, 19, 5000, {.forwards = true, .maxSpeed = 60});
        chassis.waitUntilDone();
        pros::delay(400);
        Cascade.move_relative(-1000, 300);
        pros::delay(600);
        Claw.move_voltage(12000); // score first pin and cup
        chassis.moveToPoint(80, 48, 3000, {.forwards = false, .maxSpeed = 50}); 
        chassis.waitUntilDone();
        Cascade.move_relative(-550, 800);
        Claw.move_voltage(-12000); // pickup second pin and cup
        chassis.moveToPoint(106, 19, 5000, {.maxSpeed = 55});
        chassis.waitUntilDone();
        pros::delay(500);
        Cascade.move_relative(2300, 800);
        chassis.turnToHeading(270, 600);
        chassis.moveToPoint(82, 15, 2000);
        chassis.waitUntilDone();
        pros::delay(400);
        Cascade.move_relative(-1300, 800);
        pros::delay(400);
        Claw.move_voltage(12000); // score second pin and cup
        pros::delay(400);
        //first matchload
        chassis.moveToPose(125, 15, 180, 3000,{.forwards = false});
        chassis.waitUntilDone();
        Cascade.move_relative(-1200, 800);
        pros::delay(800);
        Claw.move_voltage(-12000); // matchload third pin and cup
        chassis.moveToPoint(125, -2, 1000);
        chassis.waitUntilDone();
        chassis.moveToPoint(125, 15, 1000, {.forwards = false});
        chassis.waitUntilDone();
        chassis.turnToHeading(270, 1000);
        Cascade.move_relative(4000, 800);
        chassis.moveToPoint(90, 17, 2000,{.maxSpeed = 50});
        chassis.waitUntilDone();
        pros::delay(300);
        Cascade.move_relative(-1400, 500);
        pros::delay(500);
        Claw.move_velocity(12000);
        pros::delay(1100);
        //second matchload
        chassis.moveToPoint(125.2, 17, 2000,{.forwards = false});
        chassis.waitUntilDone();
        chassis.turnToHeading(180, 1000);
        chassis.waitUntilDone();
        Cascade.move_relative(-2200,400);
        pros::delay(1000);
        Claw.move_voltage(-12000);
        chassis.moveToPoint(125.2, 0, 2000);
        chassis.waitUntilDone();
        chassis.moveToPoint(125.2, 15, 1000, {.forwards = false});
        chassis.waitUntilDone();
        chassis.turnToHeading(270, 1400);
        Cascade.move_relative(4000, 800);
        chassis.waitUntilDone();
        chassis.moveToPoint(90, 18, 2000,{.maxSpeed = 50});
        chassis.waitUntilDone();
        pros::delay(300);
        Cascade.move_relative(-1400, 500);
        pros::delay(500);
        Claw.move_velocity(12000);
        pros::delay(1100);
        chassis.moveToPoint(125.6, 17, 2000,{.forwards = false});
        chassis.waitUntilDone();
        // third matchload
        chassis.turnToHeading(180, 1000);
        chassis.waitUntilDone();
        Cascade.move_relative(-2900,400);
        pros::delay(1000);
        Claw.move_voltage(-12000);
        chassis.moveToPoint(125.6, -2, 2000);
        chassis.waitUntilDone();
        chassis.moveToPoint(125.6, 15, 1000, {.forwards = false});
        chassis.waitUntilDone();
        chassis.turnToHeading(270, 1400);
        Cascade.move_relative(5500, 800);
        chassis.waitUntilDone();
        pros::delay(1000);
        chassis.moveToPoint(90, 18, 2000,{.maxSpeed = 50});
        chassis.waitUntilDone();
        pros::delay(300);
        Cascade.move_relative(-1400, 500);
        pros::delay(500);
        Claw.move_velocity(12000);
        pros::delay(1100);
        chassis.moveToPoint(125, 17, 2000,{.forwards = false});
        chassis.waitUntilDone();
        Claw.move_velocity(0);
        Cascade.move_absolute(0, 400);
        chassis.moveToPoint(0,110, 3000);

    }   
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
        left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        Cascade.set_zero_position(0);
        Claw.set_zero_position(0);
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
        int autonstart = 0;
        printf("Autonomous started: %s\n", selector::selectedName().c_str());
        // runs whatever was picked on the brain screen
            selector::runSelected();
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
    const int OBJECT_THRESHOLD = 125;
    const double MIN_SATURATION = 0.25;
    const double RED_MIN = 0;
    const double RED_MAX = 22;
    const double BLUE_MIN = 195;
    const double BLUE_MAX = 215;
    const uint32_t TOGGLE_LOCKOUT_MS = 400;
    int autoggledisbaled = 0;
    void autoToggleLoop() {
        opticalSensor.set_led_pwm(100);
        opticalSensor.set_integration_time(20);
        Togglemotor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);

        bool wasMatching = false;
        uint32_t lastToggle = 0;
        uint32_t lastPrint = 0;

        while (true) {
            if (autoggledisbaled != 1) {
                double hue = opticalSensor.get_hue();
                double saturation = opticalSensor.get_saturation();
                int proximity = opticalSensor.get_proximity();

                bool objectDetected =
                    proximity > OBJECT_THRESHOLD &&
                    saturation > MIN_SATURATION &&
                    std::isfinite(hue);

                bool matchingColour = false;
                if (objectDetected) {
                    if (selector::alliance() == selector::Alliance::RED) {
                        matchingColour = (hue >= RED_MIN && hue <= RED_MAX) || (hue >= 345);
                    } else {
                        matchingColour = (hue >= BLUE_MIN && hue <= BLUE_MAX);
                    }
                }

                bool toggled = false;
                if (!matchingColour && !wasMatching && proximity > OBJECT_THRESHOLD && (pros::millis() - lastToggle >= TOGGLE_LOCKOUT_MS)) {
                    Togglemotor.tare_position();
                    Togglemotor.move_absolute(180, 2000);
                    lastToggle = pros::millis();
                    toggled = true;
                }

                if (toggled || (proximity > OBJECT_THRESHOLD / 2 && pros::millis() - lastPrint >= 250)) {
                    printf("toggle: hue %.0f  sat %.2f  prox %d  -> %s\n", hue, saturation, proximity,
                        toggled          ? "TOGGLED"
                        : matchingColour ? "match (waiting)"
                        : !objectDetected ? (proximity <= OBJECT_THRESHOLD ? "too far" : "too grey")
                                        : "not our colour");
                    lastPrint = pros::millis();
                }

                wasMatching = matchingColour;
                pros::delay(20);
            }
        }
    }
    int drivething2;
    void opcontrol() {
        int CascadeMove = 0;
        // Claw.set_zero_position(30);
        left_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        right_motors.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
        Claw.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD);
        Cascade.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        // start the auto toggle (autoToggleLoop above) once. opcontrol() starts again every time the robot
        // is enabled, and a task started here keeps running after opcontrol() ends, so starting it every
        // time piles up copies
        static bool autoToggleStarted = false;
        if (!autoToggleStarted) {
            autoToggleStarted = true;
            pros::Task([] { autoToggleLoop(); }, "auto toggle");
        }
        while (true) {
            opticalSensor.set_led_pwm(100);
            // get left y and right x positions
            int RightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            chassis.arcade(leftY, RightX, false, 0.75);
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                Cascade.move_velocity(-12000);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                Cascade.move_velocity(12000);
            } else {
                Cascade.brake();
            }
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                Claw.move_voltage(12000);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
                Claw.move_voltage(-12000);
            } else {
                Claw.brake();
            } 
            // new_press: flips once per press. get_digital() flipped it every loop (40 times a second) while B was held
            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
                if (toggleBlock == 0) {
                    ToggleSolenoid.set_value(false);
                    toggleBlock = 1;
                    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
                } else if (toggleBlock == 1) {
                    ToggleSolenoid.set_value(true);
                    toggleBlock = 0;
                    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
                }
            }
            if (Cascade.get_position() > 0) {
                CascadeMove = pros::millis() + 1000;
                if (pros::millis() < CascadeMove) {
                    Cascade.move_voltage(-6000);
                    pros::delay(25);
                }
            }
            pros::delay(25);
        }    
    }
 
