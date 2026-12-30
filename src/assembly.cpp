#include "vex.h"
#include <deque>
static bool lift_auto_on = false;        // true while the Up button macro is moving the lift
static double pto_closed_at = -100000;   // when the PTO last opened (engaged the lift); big negative = no wait at startup

// Auto raise settings
static constexpr double grab_amps     = 1;   // claw current above this = holding a stack (TUNE THIS)
static constexpr int    grab_ms       = 50;   // for this long, so the claw starting up doesn't count
static constexpr double raise_deg     = 50;    // how far to raise
static constexpr double lift_down_deg = 40;    // below this = lift is down
static bool grab_raising = false;              // true while the auto raise is moving the lift
static double claw_off_at = -100000;            // last time the driver had the claw stopped or spitting out

// Auto grab settings
static constexpr double claw_close_mm = 195;    // stack closer than this = close the claw (TUNE THIS)
static constexpr double claw_open_ms  = 200;   // how long to spin -12 to open the claw (same as score_macro)
static bool auto_grab_on = false;              // true while the claw is opening or waiting for a stack
static double auto_grab_start = 0;
static double auto_grab_timeout = 0;
// What the driver stage lift (lift_stage_control) is doing right now


// The code in this file is example and can be deleted




// This function is called once at the start of user control
void Assembly::init() {
    // You can declare a task that you want to always run in user control.


    // For example a task that is always checking if the intake is moving forward while being told to,
    // and detected not, then the intake will move in reverse to unjam itself
}


// You want to put this function inside the user control loop in main.
void Assembly::control() {
    static bool initialized = false;

    if (!initialized) {
        init();
        initialized = true;
    }
    
    claw_control();
    extension_piston_control();
    // auton_button_control();
    if (btnLeft_new_press(Controller.ButtonLeft.pressing())) {   // tap Left: auto raise on / off
        auto_raise_on = !auto_raise_on;         
    }
    

    if (btnRight_new_press(Controller.ButtonRight.pressing())) lift_auto_on = true;   // tap Up: start the macro

    if (Controller.ButtonL1.pressing() || Controller.ButtonL2.pressing()) {
        lift_auto_on = false;       // L1 / L2 cancels the macro
        color_stop_on = false;
        lift_control();
    } else if (lift_auto_on) {
        color_stop_on = false;      // keep the optical task from closing the PTO mid-lift
        lift_auto_step(380);       // <-- degrees to go to
    } else if (!grab_raising) {
        cascade_motors.stop(brakeType::hold);
        toggle_motor_control();
    }
    // if (Controller.ButtonL1.pressing() || Controller.ButtonL2.pressing()) {
    //     color_stop_on = false;
    //     lift_control();
    // } else if (!grab_raising) {
    //     cascade_motors.stop(brakeType::hold);
    //     toggle_motor_control();
    // }


    // lift_stage_control();

}


// Spins intake forward if L1 is being held, reverse if L2 is being held; stops otherwise


// Lift height for each stage, in rotation sensor degrees. Stage 1 = bottom = 0
static constexpr int lift_stage_count = 12;
static constexpr double lift_stage_deg[lift_stage_count] = {35, 200, 270, 290, 400, 520, 650, 705, 800, 905, 1000, 1140};  // last two are the same so the lift doesn't try to go higher than it can

static constexpr double lift_kp = 0.25;            // volts per degree of error
static constexpr double lift_max_volt = 12;       // going up
static double lift_down_max_volt = 12;   // going down
static constexpr double lift_tolerance_deg = 20;  // this close = at the stage

// Driver: raises the lift while L1 is held, lowers it while L2 is held; holds its height otherwise
void Assembly::lift_control() {
    double height = lift_rotation.position(deg);       // read the sensor once per loop
    bool up   = Controller.ButtonL1.pressing() && height < lift_stage_deg[lift_stage_count - 1];
    bool down = Controller.ButtonL2.pressing() && height > lift_stage_deg[0];

    if (up || down) {
        if (!pto_piston.state()) {                       // PTO was closed: open it and start the 100ms wait
            pto_piston.open();
            pto_closed_at = Brain.Timer.time(msec);
        }

        double volts = up ? 12 : -lift_down_max_volt;
        cascade_motors.spin(fwd, volts, volt);          // cascade starts right away

        if (Brain.Timer.time(msec) - pto_closed_at >= 150) {
            toggle_motor.spin(fwd, volts, volt);        // PTO has had 100ms to engage
        } else {
            toggle_motor.stop(brakeType::coast);        // free-spin so the PTO gears can mesh
        }
    } else {
        cascade_motors.stop(brakeType::hold);
        toggle_motor.stop(brakeType::hold);
    }
}

// Driver: tap L1 = lift up one stage, tap L2 = lift down one stage
void Assembly::lift_stage_control() {
    static int stages[] = {0, 1, 3, 5, 7, 9};   // spots in lift_stage_deg the driver uses
    static int i = 0;                           // which one the lift is going to (0 = bottom)
    static bool moving = false;
    static bool l1_was = false;
    static bool l2_was = false;

    bool l1 = Controller.ButtonL1.pressing();
    bool l2 = Controller.ButtonL2.pressing();
    if (l1 && !l1_was && i < 5) { i++; moving = true; }   // L1 tapped: up one stage
    if (l2 && !l2_was && i > 0) { i--; moving = true; }   // L2 tapped: down one stage
    l1_was = l1;
    l2_was = l2;

    double error = lift_stage_deg[stages[i]] - lift_rotation.position(deg);
    if (std::abs(error) < lift_tolerance_deg) moving = false;   // made it

    if (!moving) {                       // at the stage: hold it, and let B / Down use toggle_motor
        cascade_motors.stop(brakeType::hold);
        toggle_motor_control();
        return;
    }

    color_stop_on = false;
    if (!pto_piston.state()) {            // PTO was closed: open it and start the 150ms wait
        pto_piston.open();
        pto_closed_at = Brain.Timer.time(msec);
    }
    double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
    cascade_motors.spin(fwd, volts, volt);
    if (Brain.Timer.time(msec) - pto_closed_at >= 150) toggle_motor.spin(fwd, volts, volt);
    else toggle_motor.stop(brakeType::coast);   // let the PTO gears mesh first
}



// Auton: moves the lift to a stage (1 = bottom, 8 = top) and waits until it gets there.
// Every loop: error = target - sensor, motor volts = error * kp.
// Gives up after timeout_ms so a jam can't freeze the auton
void Assembly::lift_to_stage(int stage, int timeout_ms) {
    if (stage < 0) stage = 0;
    if (stage > lift_stage_count - 1) stage = lift_stage_count - 1;   // see note below
    double target = lift_stage_deg[stage];
    pto_piston.open();
    for (int t = 0; t < timeout_ms; t += 10) {
        double error = target - lift_rotation.position(deg);
        if (std::abs(error) < lift_tolerance_deg) break;

        double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
        cascade_motors.spin(fwd, volts, volt);       // cascade starts right away

        if (t >= 100) {
            toggle_motor.spin(fwd, volts, volt);     // PTO has had 100ms to engage
        } else {
            toggle_motor.stop(brakeType::coast);     // free-spin so the PTO gears can mesh
        }
        task::sleep(10);
    }
    cascade_motors.stop(brakeType::hold);
    toggle_motor.stop(brakeType::hold);
}

void Assembly::lift_to_deg(double target_deg, int timeout_ms) {
    target_deg = clamp(target_deg, lift_stage_deg[0], lift_stage_deg[lift_stage_count - 1]);

    pto_piston.open();
    for (int t = 0; t < timeout_ms; t += 10) {
        double error = target_deg - lift_rotation.position(deg);
        if (std::abs(error) < lift_tolerance_deg) break;

        double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
        cascade_motors.spin(fwd, volts, volt);       // cascade starts right away

        if (t >= 150) {
            toggle_motor.spin(fwd, volts, volt);     // PTO has had 100ms to engage
        } else {
            toggle_motor.stop(brakeType::coast);     // free-spin so the PTO gears can mesh
        }
        task::sleep(10);
    }
    cascade_motors.stop(brakeType::hold);
    toggle_motor.stop(brakeType::hold);
}

// ---------------- Auton: lift in the background (for motion chaining) ----------------
// lift_to_stage blocks, so the drive had to use .wait = false + chassis.wait().
// This runs the same lift_to_stage in its own task, so the main auton thread is free
// to run normal (blocking) chained drives with min_voltage + exit_error.
static vex::task lift_bg_task;
static bool lift_bg_running = false;
static int  lift_bg_stage = 0;
static int  lift_bg_timeout = 2000;

static int lift_bg_loop() {
    assembly.lift_to_stage(lift_bg_stage, lift_bg_timeout);
    lift_bg_running = false;
    return 0;
}

// Starts moving the lift to a stage and returns right away.
// Calling it again while the lift is still moving just sends it to the new stage.
void Assembly::lift_to_stage_async(int stage, int timeout_ms) {
    if (lift_bg_running) lift_bg_task.stop();   // drop the old target, the new task takes over the motors
    lift_bg_stage   = stage;
    lift_bg_timeout = timeout_ms;
    lift_bg_running = true;
    lift_bg_task = vex::task(lift_bg_loop);
}

// Waits until the background lift is at its stage (or timed out).
// Call this before score_macro / lift_to_stage so two things don't drive the lift at once
void Assembly::lift_wait() {
    while (lift_bg_running) task::sleep(10);
}


// Driver macro: moves the lift ONE step toward target_deg.
// Called every driver loop while lift_auto_on is true, so you can still drive.
void Assembly::lift_auto_step(double target_deg) {
    target_deg = clamp(target_deg, lift_stage_deg[0], lift_stage_deg[lift_stage_count - 1]);
    double error = target_deg - lift_rotation.position(deg);

    if (std::abs(error) < lift_tolerance_deg) {   // close enough: macro done
        lift_auto_on = false;
        cascade_motors.stop(brakeType::hold);
        toggle_motor.stop(brakeType::hold);
        return;
    }

    if (!pto_piston.state()) {                      // PTO was closed: open it and start the 100ms wait
        pto_piston.open();
        pto_closed_at = Brain.Timer.time(msec);
    }

    double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
    cascade_motors.spin(fwd, volts, volt);         // cascade starts right away

    if (Brain.Timer.time(msec) - pto_closed_at >= 150) {
        toggle_motor.spin(fwd, volts, volt);       // PTO has had 100ms to engage
    } else {
        toggle_motor.stop(brakeType::coast);       // free-spin so the PTO gears can mesh
    }
}


// Auton: lowers the lift drop_deg from where it is now, then toggles the claw to let go.
// The waits let the lift settle and the piston fire before the robot moves again
void Assembly::score_macro(double drop_deg, int timeout_ms) {
    lift_wait();
    double target = lift_rotation.position(deg) - drop_deg;
    if (target < lift_stage_deg[0]) target = lift_stage_deg[0];   // never drive below the bottom stage
    for (int t = 0; t < timeout_ms; t += 10) {
        double error = target - lift_rotation.position(deg);
        if (std::abs(error) < lift_tolerance_deg) break;

        double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
        cascade_motors.spin(fwd, volts, volt);
        toggle_motor.spin(fwd, volts, volt);        task::sleep(10);
    }
    cascade_motors.stop(brakeType::hold);
    toggle_motor.stop(brakeType::hold);
    claw_spin(-12, 200);  

}
// void Assembly::claw_control() {
//     if (Controller.ButtonR1.pressing()) {
//         claw_motor.spin(fwd, 12, volt);       // -12 V while held
//     } else if (Controller.ButtonR2.pressing()) {
//         claw_motor.spin(fwd, -12, volt);        // A is on
//     } else {
//         claw_motor.stop(brakeType::hold);      // A is off
//     }
// }
static bool claw_on = true; 
void Assembly::claw_control() {
    static bool a_was_pressed = false;   // so holding A only flips it once

    bool a_pressed = Controller.ButtonA.pressing();
    if (a_pressed && !a_was_pressed) {
        claw_on = !claw_on;
    }
    a_was_pressed = a_pressed;
    if (!claw_on || Controller.ButtonR1.pressing() || Controller.ButtonR2.pressing()) claw_off_at = Brain.Timer.time(msec);

    // Hold Y = auto grab. Letting go early cancels it
    static bool y_was_pressed = false;
    bool y_pressed = Controller.ButtonY.pressing();
    if (y_pressed && !y_was_pressed) auto_grab(100000);
    if (!y_pressed) auto_grab_on = false;
    y_was_pressed = y_pressed;

    if (auto_grab_on) {
        // auto_grab_check is running the claw motor, leave it alone
    } else if (Controller.ButtonR1.pressing() || Controller.ButtonR2.pressing()) {
        claw_motor.spin(fwd, -8, volt);       // -12 V while held
    } else if (claw_on) {
        claw_motor.spin(fwd, 12, volt);        // A is on
    } else {
        claw_motor.stop(brakeType::hold);      // A is off
    }
}

// Auton: spins the claw for ms milliseconds, then holds. 12 = intake, -12 = outtake
void Assembly::claw_spin(double volts, int ms) {
    claw_motor.spin(fwd, volts, volt);
    wait(ms, msec);
    claw_motor.stop(brakeType::hold);
}

// Auto grab: opens the claw and returns right away. auto_grab_check does the rest
void Assembly::auto_grab(int timeout_ms) {
    auto_grab_start = Brain.Timer.time(msec);
    auto_grab_timeout = timeout_ms;
    auto_grab_on = true;
}

// Auton: waits until the claw has closed on a stack (or timed out)
void Assembly::auto_grab_wait() {
    while (auto_grab_on) task::sleep(10);
    wait(150, msec);          // time for the claw to close and grip
}
// Auton: use right after a drive that has .wait = false.
// Returns true if it grabbed a stack, false if the drive finished first
bool Assembly::grab_while_driving() {
    auto_grab(100000);                       // open the claw and start watching the sensor
    while (auto_grab_on && chassis.is_in_motion()) task::sleep(10);

    bool grabbed = !auto_grab_on;
    if (grabbed) {
        chassis.cancel_motion();             // stack came first: stop driving
    } else {
        auto_grab_on = false;                // drive came first: stop watching and close anyway
        claw_on = true;
        claw_motor.spin(fwd, 12, volt);
    }
    wait(150, msec);                         // time for the claw to close and grip
    return grabbed;
}

// Runs the whole match from optical_loop: open the claw, wait for a stack, close and intake
static void auto_grab_check() {
    static int seen = 0;
    if (!auto_grab_on) { seen = 0; return; }

    double now = Brain.Timer.time(msec);
    double elapsed = now - auto_grab_start;
    claw_off_at = now;                                   // not holding anything yet, so no auto raise

    if (elapsed < claw_open_ms) {                        // 1. open the claw
        assembly.claw_motor.spin(fwd, -12, volt);
        seen = 0;
        return;
    }
    assembly.claw_motor.stop(brakeType::hold);           // 2. stay open and watch the sensor

    bool in_range = assembly.claw_distance.isObjectDetected() && assembly.claw_distance.objectDistance(mm) < claw_close_mm;
    seen = in_range ? seen + 1 : 0;

    if (seen >= 3 || elapsed > auto_grab_timeout) {      // 3. stack is there (or gave up): close and intake
        auto_grab_on = false;
        claw_on = true;
        assembly.claw_motor.spin(fwd, 12, volt);
    }
}



// True when the optical sensor sees the alliance color picked in the auton selector
bool Assembly::sees_alliance_color() {
    if (!optical_sensor.isNearObject()) return false;   // nothing in front, ignore the hue
    double hue = optical_sensor.hue();

    if (auton_scr->get_alliance_color() == mik::alliance_colors::RED) {
        return hue >= 350 || hue <= 10;    // red
    }
    return hue >= 190 && hue <= 250;    // blue
    // return hue >= 350 || hue <= 10;     //red
}


// Auto raise, runs the whole match: when the claw grabs a stack with the lift down, raise it a bit.
// Works once, then resets when the lift goes back down
static void grab_check() {
    static bool armed = true;       // lift is down and ready for a stack
    static bool was_busy = false;
    static int held_ms = 0;
    static int raise_ms = 0;
    static double target = 0;

    double height = assembly.lift_rotation.position(deg);
    bool busy = lift_bg_running || lift_auto_on || Controller.ButtonL1.pressing() || Controller.ButtonL2.pressing();
    bool claw_off = Brain.Timer.time(msec) - claw_off_at < 200;   // claw stopped with A, or spitting out
    held_ms = (!claw_off && assembly.claw_motor.current() > grab_amps) ? held_ms + 10 : 0;

    if (was_busy && height < lift_down_deg) armed = true;            // lift came back down: reset
    if (!grab_raising && height >= lift_down_deg) armed = false;     // lift is already up
    was_busy = busy;

    if (busy) {                     // auton or driver is moving the lift: let them have it
        grab_raising = false;
        return;
    }

    if (!assembly.auto_raise_on) {  // auto raise is switched off
        if (grab_raising) {         // switched off in the middle of a raise: stop the lift
            assembly.cascade_motors.stop(brakeType::hold);
            if (assembly.pto_piston.state()) assembly.toggle_motor.stop(brakeType::hold);
            grab_raising = false;
        }
        return;
    }

    if (grab_raising) {
        raise_ms += 10;
        if (height >= target || raise_ms > 500) {
            assembly.cascade_motors.stop(brakeType::hold);
            if (assembly.pto_piston.state()) assembly.toggle_motor.stop(brakeType::hold);
            grab_raising = false;
        }
        return;
    }

    bool toggle_still = std::abs(assembly.toggle_motor.velocity(rpm)) < 20;   // not flipping a toggle
    if (armed && held_ms > grab_ms && toggle_still) {
        armed = false;
        grab_raising = true;
        raise_ms = 0;
        target = height + raise_deg;
        assembly.cascade_motors.spin(fwd, 12, volt);
        if (assembly.pto_piston.state()) assembly.toggle_motor.spin(fwd, 12, volt);   // PTO open: it helps lift
    }
}

// Runs the whole match (started in pre_auton). While color_stop_on is true,
// spins toggle_motor and stops it when our alliance color is seen
int Assembly::optical_loop() {
    optical_sensor.setLight(ledState::on);
    optical_sensor.setLightPower(100);
    optical_sensor.integrationTime(3);

    bool was_installed = optical_sensor.installed();

    while (true) {
        // Re-send LED settings every loop: the sensor forgets them if it
        // disconnects/reconnects, and a one-time call can get lost
        bool is_installed = optical_sensor.installed();
        if (is_installed && !was_installed) {
            optical_sensor.integrationTime(3);   // restore after a reconnect
        }
        was_installed = is_installed;
        optical_sensor.setLight(ledState::on);
        optical_sensor.setLightPower(100);

        if (color_stop_on) {
            pto_piston.close();
            if (sees_alliance_color()) {
                toggle_motor.stop(brakeType::hold);
            } else {
                toggle_motor.spin(fwd, 12, volt);
            }
        }
        lift_down_max_volt = claw_motor.current() > grab_amps ? 7 : 12;   // slower going down with a stack
        auto_grab_check();   // auto grab
        grab_check();   // auto raise
        task::sleep(10);
    }
    return 0;
}

// Auton: spins toggle_motor until our color is seen, then stops. Gives up after timeout_ms
void Assembly::spin_until_color(int timeout_ms) {
    pto_piston.close();
    wait(200, msec);  
    for (int t = 0; t < timeout_ms; t += 10) {
        if (sees_alliance_color()) break;
        toggle_motor.spin(fwd, 12, volt);
        task::sleep(10);
    }
    toggle_motor.stop(brakeType::hold);
}

// Hold Down = color stop mode. Otherwise each press of B flips toggle_motor on/off
void Assembly::toggle_motor_control() {
    if (Controller.ButtonB.pressing()) {
        pto_piston.close(); 
        wait(150, msec);              // let the piston close before spinning
        color_stop_on = true;    // the optical task controls the motor
        return;                  // don't touch the motor here, or the two fight
    }
    color_stop_on = false;

    if (Controller.ButtonDown.pressing()) {
        pto_piston.close(); 
        wait(150, msec);              // let the piston close before spinning
        toggle_motor.spin(fwd, 12, volt);
    } else {
        toggle_motor.stop(brakeType::hold);
    }
}


void Assembly::extension_piston_control() {
    if (btnUp_new_press(Controller.ButtonUp.pressing())) {
        extension_piston.toggle();
    }
}

// void Assembly::auton_button_control() {
//     if (!btnLeft_new_press(Controller.ButtonLeft.pressing())) return;

//     chassis.stop_behavior = brakeType::undefined;               // stop like a real auton (driver uses coast)
//     chassis.set_coordinates(-62.5, 0, 90);
//     blue_left_winpoint(false, mik::auto_variation::ONE, false); // false = run the auton, not calibrate
//     lift_wait();                                                // let the background lift finish so it doesn't fight L1/L2
//     chassis.set_brake_type(brakeType::coast);                  // back to driver stopping
// }

