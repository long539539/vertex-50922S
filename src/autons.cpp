#include "vex.h"
#include "rcl-config.h"
#include "ekf.h"
#include "datalog.h"
// Watches the claw distance sensor during a non-blocking drive and toggles the claw
// as soon as something is in range. Returns false if the motion ended without seeing anything



void default_constants() {
    // Each controller constant in the form of throttle, turn (deadband, min_output, curve_gain), desaturate_bias.
    chassis.set_control_constants(5, 10, 1.019, 5, 10, 1.022, 0.5);

    // Each constant set is in the form of (maxVoltage, kP, kI, kD, startI, slew).
    chassis.set_drive_constants(10, 1.5, .02, 18, 3, 0);
chassis.set_heading_constants(10, .4, .01, 4, 4, 0);;
    chassis.set_turn_constants(12, .5, .019, 5.5, 10, 0);
    chassis.set_swing_constants(12, .4, .01, 2.95, 15, 0);

    // Each exit condition set is in the form of (settle_error, settle_time, timeout).
    chassis.set_turn_exit_conditions(1, 100, 1500);
    chassis.set_drive_exit_conditions(1, 100, 5000);
    chassis.set_swing_exit_conditions(1, 100, 3000);

    constants.boomerang_lead = .5;
    constants.boomerang_drift = 6;
}

/* When creating autons with odometry, use a path planner, https://path.jerryio.com/.
If your robot is not lining up with the points, double check you set up your odometry correctly */

// ---------- RCL debug screen ----------
// One line per sensor: raw distance, then the position that sensor says the robot is at.
std::string rcl_sensor_line(vex::distance& d, RclSensor& s) {
    if (!d.installed()) return "unplugged    ";
    if (!d.isObjectDetected()) return "none    ";
    double inches = d.objectDistance(vex::inches);
    std::string text = to_string_float(inches, 1, false) + " in  ->  ";
    if (inches > 50) return text + "too far    ";   // keep 50 the same as max range in rcl-config.cpp
    auto c = s.getBotCoord(RclMain.getRclPose());
    if (c.first == CoordType::X) return text + "X " + to_string_float(c.second, 2, false) + "    ";
    if (c.first == CoordType::Y) return text + "Y " + to_string_float(c.second, 2, false) + "    ";
    return text + "--    ";                          // not square to a wall, or blocked by an obstacle
}

// // Shows live RCL numbers on the brain screen. Call it after RclMain.startTracking().
void show_rcl_screen() {
    console_scr->reset();
    UI_select_scr(console_scr->get_console_screen());

    console_scr->add("Odom: ", []() {
        return "X " + to_string_float(chassis.get_X_position(), 2, false) +
               "  Y " + to_string_float(chassis.get_Y_position(), 2, false) +
               "  H " + to_string_float(chassis.get_absolute_heading(), 1, false) + "    ";
    });
    console_scr->add("RCL:  ", []() {
        RclPose p = RclMain.getRclPose();
        return "X " + to_string_float(p.x, 2, false) + "  Y " + to_string_float(p.y, 2, false) + "    ";
    });
    console_scr->add("Gap:  ", []() {
        RclPose p = RclMain.getRclPose();
        return "X " + to_string_float(p.x - chassis.get_X_position(), 2, false) +
               "  Y " + to_string_float(p.y - chassis.get_Y_position(), 2, false) + "    ";
    });
    console_scr->add("Rear:  ", []() { return rcl_sensor_line(rear_dist, rear_rcl); });
    console_scr->add("Left:  ", []() { return rcl_sensor_line(left_dist, left_rcl); });
    console_scr->add("Right: ", []() { return rcl_sensor_line(right_dist, right_rcl); });
}

std::string blue_left_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue left winpoint";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-63.5, -10, 90);

        return "";
    }
    ekf.start(false);      // false = watch only, does not steer the robot
    show_ekf_screen();
    datalog.ekf_test(15);
    assembly.auto_raise_on = false;
    assembly.lift_rotation.resetPosition();
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.spin_until_color(300);
    assembly.lift_to_stage_async(1, 1000);
    chassis.drive_to_pose(-50, -20, 130, {.max_voltage = 12, .timeout = 850});
    assembly.score_macro(120);
    chassis.drive_to_pose(-59, -8, 160, {.max_voltage = 12, .timeout = 700, .direction = reverse});
    assembly.lift_to_stage_async(2, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-59.5, -17, 235, {.max_voltage = 8, .timeout = 1250, .lead =0.3});
    assembly.lift_to_stage_async(5, 1000);
    chassis.drive_to_pose(-54, -10, 0, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500, .direction = reverse});
    chassis.drive_to_pose(-48, 22, 20, {.max_voltage = 12, .timeout = 1300, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-57, 10, 0, {.max_voltage = 12, .timeout = 750, .direction = reverse});
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-60, 20, 305, {  .max_voltage = 12, .timeout = 1250});
    assembly.lift_to_stage_async(6, 1500);
    chassis.drive_to_pose(-54, 10, 160, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500, .direction = reverse});
    assembly.lift_to_stage_async(4, 1500);
    chassis.drive_to_pose(-48, -25, 200, {.max_voltage = 12, .timeout = 1550, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.drive_to_pose(-36, -4, 200, {.max_voltage = 12, .min_voltage = 3, .timeout = 2000});
    chassis.drive_to_pose(-25, -24, 150, {.min_voltage = 8, .timeout = 2000, .wait = false ,.direction = fwd});
    assembly.grab_while_driving();
    assembly.lift_to_stage_async(5, 1500);
    chassis.drive_to_pose(-46, -14, 0, {.max_voltage = 12, .timeout = 1200, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-30, -30, 0, {.max_voltage = 12, .min_voltage = 3, .timeout = 2000, .direction = reverse});
    assembly.claw_motor.spin(fwd, 12, volt); 
    chassis.drive_to_pose(-48, -46, 220, {.min_voltage = 8, .timeout = 2000, .wait = false ,.direction = fwd});
    assembly.grab_while_driving();
    assembly.lift_to_stage_async(8, 1500);
    chassis.drive_to_pose(-48, -26, 0, {.max_voltage = 12, .timeout = 800, .direction = fwd});
    assembly.score_macro(120);

    


    // //loader
    // chassis.drive_to_pose(-60, -53, 270, {.max_voltage = 8, .timeout = 1000});
    // wait(300, msec);
    // chassis.drive_to_pose(-46, -53, 270, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    // assembly.lift_to_stage_async(7, 1500);
    // chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-45, -26, 0, {.max_voltage = 8, .timeout = 1000});
    // assembly.score_macro(80);
    // assembly.lift_to_stage_async(0, 1500);
    // chassis.drive_to_pose(-50, -53, 10, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    // assembly.claw_motor.spin(fwd, 12, volt);
    // chassis.turn_to_angle(270, {.max_voltage = 12, .timeout = 1500});

    // chassis.drive_to_pose(-58, -53, 270, {.max_voltage = 8, .timeout = 1000});
    // wait(250, msec);
    // chassis.drive_to_pose(-44, -53, 270, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    // assembly.lift_to_stage_async(9, 2000);
    // chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-43, -26, 0, {.max_voltage = 5, .timeout = 2000});
    // assembly.claw_motor.spin(fwd, -12, volt);
    // assembly.lift_to_stage_async(0, 1500);
    // chassis.drive_to_pose(-48, -54, 10, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    // assembly.claw_motor.spin(fwd, 12, volt);
    // chassis.turn_to_angle(270, {.max_voltage = 12, .timeout = 1500});

    // //second goal
    // chassis.drive_to_pose(-58, -54, 270, {.max_voltage = 8, .timeout = 1000});
    // wait(400, msec);
    // chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    // assembly.lift_to_stage_async(1, 2000);
    // chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-22, -45, 90, {.max_voltage = 8, .timeout = 1000});
    // assembly.score_macro(120);
    // chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    // chassis.reset_axis(rear_sensor,left_wall,5);
    // chassis.reset_axis(right_sensor,bottom_wall,5);
    // assembly.lift_to_stage_async(1, 1500);
    // assembly.claw_motor.spin(fwd, 12, volt);
    // assembly.lift_to_stage_async(0, 1500);

    // chassis.drive_to_pose(-58, -56, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    // wait(250, msec);
    // chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    // assembly.lift_to_stage_async(3, 2000);
    // chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-22, -46, 90, {.max_voltage = 8, .timeout = 1000});
    // assembly.score_macro(80);
    // assembly.lift_to_stage_async(0, 1500);    
    // chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    // chassis.reset_axis(rear_sensor,left_wall,5);
    // chassis.reset_axis(right_sensor,bottom_wall,5);
    // assembly.claw_motor.spin(fwd, 12, volt);

    // chassis.drive_to_pose(-58, -56, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    // wait(250, msec);
    // chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    // assembly.lift_to_stage_async(5, 2000);
    // chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-22, -46, 90, {.max_voltage = 8, .timeout = 1000});
    // assembly.score_macro(80);
    // assembly.lift_to_stage_async(0, 1500);    
    // chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    // chassis.reset_axis(rear_sensor,left_wall,5);
    // chassis.reset_axis(right_sensor,bottom_wall,5);
    // assembly.claw_motor.spin(fwd, 12, volt);

    // chassis.drive_to_pose(-61, -56, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    // wait(250, msec);
    // chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    // assembly.lift_to_stage_async(7, 2000);
    // chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(-24, -46, 90, {.max_voltage = 8, .timeout = 1000});
    // assembly.score_macro(80);
    // assembly.lift_to_stage_async(0, 1500);    
    // chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    // chassis.reset_axis(rear_sensor,left_wall,5);
    // chassis.reset_axis(right_sensor,bottom_wall,5);
    // assembly.claw_motor.spin(fwd, 12, volt);

    // //toggle + mid
    // chassis.drive_to_pose(-61, -56, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    // wait(400, msec);
    // chassis.drive_to_pose(10, -57, 270, {.max_voltage = 12, .timeout = 2500, .direction = reverse});
    // chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    // chassis.drive_to_pose(10, -62, 0, {.max_voltage = 12, .timeout = 700, .direction = reverse});
    // assembly.spin_until_color(1500);
    // assembly.lift_to_stage_async(4, 1000);
    // chassis.drive_to_pose(5, 0, 330, {.max_voltage = 12, .timeout = 1500});
    // assembly.score_macro(120);


    
    return "";
}
std::string blue_left_sawp(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue left sawp";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-63.5, -10, 90);

        return "";
    }

    ekf.start(false);      // false = watch only, does not steer the robot
    show_ekf_screen();
    assembly.auto_raise_on = false;
    assembly.lift_rotation.resetPosition();
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.spin_until_color(300);
    assembly.lift_to_stage_async(1, 1000);
    chassis.drive_to_pose(-50, -20, 130, {.max_voltage = 12, .timeout = 850});
    assembly.score_macro(120);
    chassis.drive_to_pose(-59, -8, 160, {.max_voltage = 12, .timeout = 6000, .direction = reverse});
    assembly.lift_to_stage_async(2, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-59, -21, 235, {.max_voltage = 8, .timeout = 1300, .lead =0.3});
    assembly.lift_to_stage_async(5, 1000);
    chassis.drive_to_pose(-54, -10, 0, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500, .direction = reverse});
    chassis.drive_to_pose(-48, 22, 20, {.max_voltage = 12, .timeout = 1300, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-57, 10, 0, {.max_voltage = 12, .timeout = 750, .direction = reverse});
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-60, 20, 305, {  .max_voltage = 12, .timeout = 1300});
    assembly.lift_to_stage_async(6, 1500);
    chassis.drive_to_pose(-54, 10, 160, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500, .direction = reverse});
    assembly.lift_to_stage_async(3, 1500);
    chassis.drive_to_pose(-48, -25, 200, {.max_voltage = 12, .timeout = 1550, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.drive_to_pose(-36, -4, 200, {.max_voltage = 12, .min_voltage = 3, .timeout = 2000});
    chassis.drive_to_pose(-25, -24, 150, {.min_voltage = 8, .timeout = 2000, .wait = false ,.direction = fwd});
    assembly.grab_while_driving();
    assembly.lift_to_stage_async(5, 1500);
    chassis.drive_to_pose(-46, -14, 0, {.max_voltage = 12, .timeout = 1200, .direction = fwd});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-30, -30, 0, {.max_voltage = 12, .min_voltage = 3, .timeout = 2000, .direction = reverse});
    assembly.claw_motor.spin(fwd, 12, volt); 
    chassis.drive_to_pose(-48, -46, 220, {.min_voltage = 8, .timeout = 2000, .wait = false ,.direction = fwd});
    assembly.grab_while_driving();
    assembly.lift_to_stage_async(8, 1500);
    chassis.drive_to_pose(-48, -26, 0, {.max_voltage = 12, .timeout = 800, .direction = fwd});
    assembly.score_macro(120);
    // Place start of autonoumous here

    return "";
}
std::string blue_left_elim(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue left elim";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }
    datalog.drive_test(24);

    // Place start of autonoumous here

    return "";
}
std::string blue_right_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue right winpoint";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-7, -62.5, 0);

        return "";
    }
    // Place start of autonoumous here
    
    
    return "";
}
std::string blue_right_sawp(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue right sawp";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    // Place start of autonoumous here

    return "";
}
std::string blue_right_elim(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "blue right elim";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }
    datalog.turn_test(90);
    // Place start of autonoumous here

    return "";
}

std::string red_left_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red left winpoint";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-62.5, -7, 90);

        return "";
    }

    // Place start of autonoumous here


    return "";
}
std::string red_left_sawp(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red left sawp";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    // Place start of autonoumous here

    return "";
}
std::string red_left_elim(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red left elim";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    // Place start of autonoumous here

    return "";
}
std::string red_right_winpoint(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red right winpoint";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-7, -62.5, 0);

        return "";
    }
    // Place start of autonoumous here

    return "";
}
std::string red_right_sawp(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red right sawp";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    // Place start of autonoumous here

    return "";
}
std::string red_right_elim(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "red right elim";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(0, 0, 0);

        return "";
    }

    // Place start of autonoumous here

    return "";
}
std::string skills(bool calibrate, auto_variation var, bool get_name) {
    if (get_name) return "skills";

    // Mirror autons here

    if (calibrate) {
        // Run startup sequence that you want in pre-auton, do before field controller plug in
        chassis.set_coordinates(-62.5, 0, 90);
    
        return "";
    }
    assembly.lift_rotation.resetPosition();
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.pto_piston.toggle();
    assembly.spin_until_color(1500);
    assembly.lift_to_stage_async(1, 1000);
    chassis.drive_to_pose(-49, -27, 180, {.max_voltage = 12, .timeout = 2000});
    assembly.score_macro(120);
    chassis.drive_to_pose(-49, -7, 180, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    assembly.lift_to_stage_async(2, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-23.5, -26, 135, {.max_voltage = 10, .min_voltage = 4, .timeout = 2000});
    assembly.lift_to_stage_async(3, 1000);
    chassis.drive_to_pose(-48, -23, 270, {.max_voltage = 10, .timeout = 1500, .direction = fwd});
    assembly.score_macro(80);
    chassis.drive_to_pose(-30, -24, 270, {.max_voltage = 12, .timeout = 1500});
    assembly.lift_to_stage_async(0, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.drive_to_pose(-50, -46, 225, {.max_voltage = 10, .min_voltage = 4, .timeout = 2000});
    assembly.lift_to_stage_async(5, 1000);
    chassis.drive_to_pose(-49, -24, 0, {.max_voltage = 10, .timeout = 1500, .direction = fwd});
    assembly.lift_wait();
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-54, -54, 10, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.turn_to_angle(270, {.max_voltage = 12, .timeout = 1500});

    //loader
    chassis.drive_to_pose(-60, -55, 270, {.max_voltage = 8, .timeout = 1000});
    wait(300, msec);
    chassis.drive_to_pose(-46, -55, 270, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    assembly.lift_to_stage_async(7, 1500);
    chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-45, -26, 0, {.max_voltage = 8, .timeout = 1000});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-50, -55, 10, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.turn_to_angle(270, {.max_voltage = 12, .timeout = 1500});

    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 1000});
    wait(250, msec);
    chassis.drive_to_pose(-44, -55, 270, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    assembly.lift_to_stage_async(9, 2000);
    chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-43, -26, 0, {.max_voltage = 5, .timeout = 2000});
    assembly.claw_motor.spin(fwd, -12, volt);
    assembly.lift_to_stage_async(0, 1500);
    chassis.drive_to_pose(-48, -55, 10, {.max_voltage = 12, .min_voltage = 8, .timeout = 1500});
    assembly.claw_motor.spin(fwd, 12, volt);
    chassis.turn_to_angle(270, {.max_voltage = 12, .timeout = 1500});

    //second goal
    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 1000});
    wait(400, msec);
    chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    assembly.lift_to_stage_async(1, 2000);
    chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-22, -45, 90, {.max_voltage = 8, .timeout = 1000});
    assembly.score_macro(120);
    chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    chassis.reset_axis(rear_sensor,left_wall,5);
    chassis.reset_axis(right_sensor,bottom_wall,5);
    assembly.lift_to_stage_async(1, 1500);
    assembly.claw_motor.spin(fwd, 12, volt);
    assembly.lift_to_stage_async(0, 1500);

    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    wait(250, msec);
    chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    assembly.lift_to_stage_async(3, 2000);
    chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-22, -46, 90, {.max_voltage = 8, .timeout = 1000});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);    
    chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    chassis.reset_axis(rear_sensor,left_wall,5);
    chassis.reset_axis(right_sensor,bottom_wall,5);
    assembly.claw_motor.spin(fwd, 12, volt);

    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    wait(250, msec);
    chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    assembly.lift_to_stage_async(5, 2000);
    chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-22, -46, 90, {.max_voltage = 8, .timeout = 1000});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);    
    chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    chassis.reset_axis(rear_sensor,left_wall,5);
    chassis.reset_axis(right_sensor,bottom_wall,5);
    assembly.claw_motor.spin(fwd, 12, volt);

    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    wait(250, msec);
    chassis.drive_to_pose(-44, -48, 225, {.max_voltage = 12, .timeout = 1500});
    assembly.lift_to_stage_async(7, 2000);
    chassis.turn_to_angle(90, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(-24, -46, 90, {.max_voltage = 8, .timeout = 1000});
    assembly.score_macro(80);
    assembly.lift_to_stage_async(0, 1500);    
    chassis.drive_to_pose(-44, -44, 90, {.max_voltage = 12, .timeout = 1500, .direction = reverse});
    chassis.reset_axis(rear_sensor,left_wall,5);
    chassis.reset_axis(right_sensor,bottom_wall,5);
    assembly.claw_motor.spin(fwd, 12, volt);

    //toggle + mid
    chassis.drive_to_pose(-58, -55, 270, {.max_voltage = 8, .timeout = 2000, .direction = fwd});
    wait(400, msec);
    chassis.drive_to_pose(12, -57, 270, {.max_voltage = 12, .timeout = 2500, .direction = reverse});
    chassis.turn_to_angle(0, {.max_voltage = 12, .timeout = 1500});
    chassis.drive_to_pose(12, -62, 0, {.max_voltage = 12, .timeout = 700, .direction = reverse});
    assembly.spin_until_color(1500);
    assembly.lift_to_stage_async(4, 1000);
    chassis.drive_to_pose(6, 0, 330, {.max_voltage = 12, .timeout = 1500});
    assembly.score_macro(120);


    return "";
}
