#pragma once

// EKF position tracking for mikLib.
// Combines the tracking wheels, the inertial sensor and the distance sensors into one X, Y, heading.
//
// It reads everything from robot-config.cpp (tracking wheels, distance sensors and their offsets) and the
// goals/loaders from rcl-config.cpp, so there is nothing to enter twice.
// The numbers to tune are at the top of src/ekf.cpp.
//
// Do not run it at the same time as RclMain.startTracking(): both move the robot's position.

#include <cstdint>

struct EkfSensorInfo {
    float reading = 0;      // inches, what the sensor says
    float expected = 0;     // inches, what the EKF thinks it should say
    char state = '-';       // U = used, R = rejected, B = blocked by a goal/loader, A = bad angle, F = too far or too close, - = nothing seen
};

class EkfTracking {
public:
    /** @brief Starts the EKF in the background. Call it after chassis.set_coordinates().
     *  @param move_robot true = the robot drives with the EKF position.
     *                    false = watch only: the EKF runs and shows on screen, but driving is unchanged. */
    void start(bool move_robot = true);
    void stop();

    float x() const { return x_; }
    float y() const { return y_; }
    float heading() const;          // degrees, 0 to 360
    float x_error() const;          // inches, how unsure the EKF is about X
    float y_error() const;          // inches, how unsure the EKF is about Y
    float heading_change() const;   // degrees, total correction made to the inertial heading

    static const int max_sensors = 6;
    EkfSensorInfo sensors[max_sensors];

private:
    static int task_entry(void* self);
    void loop();
    void reset_to_chassis();
    void predict(float dt);
    void correct();
    void correct_from_wall(float reading, float mount_x, float mount_y, float facing, EkfSensorInfo& info);
    void move_chassis(float dt);
    void remember_chassis();

    // The estimate: x and y in inches, h in radians
    float x_ = 0, y_ = 0, h_ = 0;
    // How unsure it is (covariance matrix)
    float P_[3][3] = {{0}};
    // Robot speed: field x and y in in/s, turning in rad/s
    float vx_ = 0, vy_ = 0, vh_ = 0;

    // Last readings
    float last_forward_ = 0, last_sideways_ = 0, last_heading_ = 0;
    float last_chassis_x_ = 0, last_chassis_y_ = 0;
    float heading_change_ = 0;

    bool move_robot_ = true;
    bool running_ = false;
    vex::task task_;
};

extern EkfTracking ekf;

/** @brief Shows live EKF numbers on the brain screen. Call it after ekf.start(). */
void show_ekf_screen();