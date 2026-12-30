#pragma once

#include "vex.h"

using namespace vex;

// The internals of this class is example code and can be deleted

// This is example code for a push back robot with two 5.5W motors on the lower intake,
// 11W motor on the top intake, a scraper, and wing

class Assembly {
public:
/* Create your devices here */
    static mik::motor_group cascade_motors;
    static mik::motor toggle_motor;
    static mik::piston pto_piston;
    static mik::motor claw_motor;
    static mik::piston extension_piston;
    static vex::distance claw_distance;
/* Examples of other vex devices you may need */
    static vex::rotation lift_rotation;
    static vex::optical optical_sensor;
    static vex::limit limit_switch;
    
    void init();
    void control();

    
    void extension_piston_control();
    void auton_button_control();
    void lift_control();
    void lift_stage_control();   // driver: L1 = up one stage, L2 = score, Right = all the way down
    void lift_to_stage(int stage, int timeout_ms = 2000);
    void lift_to_deg(double target_deg, int timeout_ms = 2000);
    void lift_to_stage_async(int stage, int timeout_ms = 2000);  // auton: same as lift_to_stage but returns right away, so drives can chain
    void lift_wait();                                           // auton: waits until lift_to_stage_async is done
    void lift_auto_step(double target_deg);
    void score_macro(double drop_deg = 60, int timeout_ms = 800);
    void claw_control();
    void claw_spin(double volts, int ms);
    void auto_grab(int timeout_ms = 3000);   // opens the claw, then closes + intakes when a stack is in range
    void auto_grab_wait();                   // auton: waits until auto_grab has closed the claw
    void toggle_motor_control();
    bool grab_while_driving();               // auton: ends when the claw grabs or the drive finishes
    
    bool auto_raise_on = true;            // false = the lift does not raise by itself when the claw grabs
    static bool color_stop_on;            // true = toggle_motor spins until it sees our color
    static bool sees_alliance_color();    // true when the sensor sees the color picked in the selector
    void spin_until_color(int timeout_ms = 1500);
    static vex::task optical_task;        // public so main.cpp can start it
    static int optical_loop();
private:
    

    
};