#include "vex.h"
#include <deque>
// static constexpr double lift_auto_target_deg = 1000; //190;  // where the Up macro sends the lift
static double pto_closed_at = -100000;   // when the PTO last closed; big negative = no wait at startup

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

    if (Controller.ButtonL1.pressing() || Controller.ButtonL2.pressing()) {
        color_stop_on = false;
        lift_control();
    } else {
        cascade_motors.stop(brakeType::hold);
        toggle_motor_control();
    }


    // lift_stage_control();

}


// Spins intake forward if L1 is being held, reverse if L2 is being held; stops otherwise


// Lift height for each stage, in rotation sensor degrees. Stage 1 = bottom = 0
static constexpr int lift_stage_count = 10;
static constexpr double lift_stage_deg[lift_stage_count] = {30, 250, 300, 350, 460, 555, 650, 735, 1200, 1300};  // last two are the same so the lift doesn't try to go higher than it can

static constexpr double lift_kp = 0.25;            // volts per degree of error
static constexpr double lift_max_volt = 12;       // going up
static constexpr double lift_down_max_volt = 9;   // going down
static constexpr double lift_tolerance_deg = 20;  // this close = at the stage

// Driver: raises the lift while L1 is held, lowers it while L2 is held; holds its height otherwise
void Assembly::lift_control() {
    double height = lift_rotation.position(deg);       // read the sensor once per loop
    bool up   = Controller.ButtonL1.pressing();
    bool down = Controller.ButtonL2.pressing() && height > lift_stage_deg[0];

    if (up || down) {
        if (pto_piston.state()) {                       // PTO was open: close it and start the 100ms wait
            pto_piston.close();
            pto_closed_at = Brain.Timer.time(msec);
        }

        double volts = up ? 12 : -12;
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
    if (pto_piston.state()) {            // PTO was open: close it and start the 150ms wait
        pto_piston.close();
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
    pto_piston.close();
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

    pto_piston.close();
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


// Driver macro: moves the lift ONE step toward lift_auto_target_deg.
// Called every driver loop while lift_auto_on is true, so you can still drive.
// void Assembly::lift_auto_step() {
//     double error = lift_auto_target_deg - lift_rotation.position(deg);

//     if (std::abs(error) < lift_tolerance_deg) {   // close enough: macro done
//         lift_auto_on = false;
//         cascade_motors.stop(brakeType::hold);
//         toggle_motor.stop(brakeType::hold);
//         return;
//     }

//     if (pto_piston.state()) {                      // PTO was open: close it and start the 100ms wait
//         pto_piston.close();
//         pto_closed_at = Brain.Timer.time(msec);
//     }

//     double volts = clamp(error * lift_kp, -lift_down_max_volt, lift_max_volt);
//     cascade_motors.spin(fwd, volts, volt);         // cascade starts right away

//     if (Brain.Timer.time(msec) - pto_closed_at >= 150) {
//         toggle_motor.spin(fwd, volts, volt);       // PTO has had 100ms to engage
//     } else {
//         toggle_motor.stop(brakeType::coast);       // free-spin so the PTO gears can mesh
//     }
// }


// Auton: lowers the lift drop_deg from where it is now, then toggles the claw to let go.
// The waits let the lift settle and the piston fire before the robot moves again
void Assembly::score_macro(double drop_deg, int timeout_ms) {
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
    claw_spin(-12, 300);  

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

void Assembly::claw_control() {
    static bool claw_on = true;         // flipped by each press of A
    static bool a_was_pressed = false;   // so holding A only flips it once

    bool a_pressed = Controller.ButtonA.pressing();
    if (a_pressed && !a_was_pressed) {
        claw_on = !claw_on;
    }
    a_was_pressed = a_pressed;

    if (Controller.ButtonR1.pressing() || Controller.ButtonR2.pressing()) {
        claw_motor.spin(fwd, -12, volt);       // -12 V while held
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

// Runs the whole match (started in pre_auton). While color_stop_on is true,
// spins toggle_motor and stops it when our alliance color is seen
int Assembly::optical_loop() {
    optical_sensor.setLight(ledState::on);
    optical_sensor.setLightPower(100);
    optical_sensor.integrationTime(5);

    bool was_installed = optical_sensor.installed();

    while (true) {
        // Re-send LED settings every loop: the sensor forgets them if it
        // disconnects/reconnects, and a one-time call can get lost
        bool is_installed = optical_sensor.installed();
        if (is_installed && !was_installed) {
            optical_sensor.integrationTime(5);   // restore after a reconnect
        }
        was_installed = is_installed;
        optical_sensor.setLight(ledState::on);
        optical_sensor.setLightPower(100);

        if (color_stop_on) {
            pto_piston.open();
            if (sees_alliance_color()) {
                toggle_motor.stop(brakeType::hold);
            } else {
                toggle_motor.spin(fwd, -12, volt);
            }
        }

        task::sleep(10);
    }
    return 0;
}

// Auton: spins toggle_motor until our color is seen, then stops. Gives up after timeout_ms
void Assembly::spin_until_color(int timeout_ms) {
    pto_piston.open();
    wait(200, msec);  
    for (int t = 0; t < timeout_ms; t += 10) {
        if (sees_alliance_color()) break;
        toggle_motor.spin(fwd, -12, volt);
        task::sleep(10);
    }
    toggle_motor.stop(brakeType::hold);
}

// Hold Down = color stop mode. Otherwise each press of B flips toggle_motor on/off
void Assembly::toggle_motor_control() {
    if (Controller.ButtonB.pressing()) {
        pto_piston.open(); 
        wait(150, msec);              // let the piston open before spinning
        color_stop_on = true;    // the optical task controls the motor
        return;                  // don't touch the motor here, or the two fight
    }
    color_stop_on = false;

    if (Controller.ButtonDown.pressing()) {
        pto_piston.open(); 
        wait(150, msec);              // let the piston open before spinning
        toggle_motor.spin(fwd, -12, volt);
    } else {
        toggle_motor.stop(brakeType::hold);
    }
}


void Assembly::extension_piston_control() {
    if (Controller.ButtonUp.pressing()) {
        extension_piston.toggle();
    }
}

