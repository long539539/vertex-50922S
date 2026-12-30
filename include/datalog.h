#pragma once

// Test recorder. Saves one spreadsheet file per test on the brain's microSD card:
//   drive1.csv, drive2.csv, ...   turn1.csv, ...   ekf1.csv, ...
// Controller: two short buzzes = saved. One long buzz = no card, or saving failed.

class DataLog {
public:
    /** @brief Drives this many inches (negative = backward), records it and saves it. */
    void drive_test(float inches);
    /** @brief Turns to this heading in degrees, records it and saves it. */
    void turn_test(float heading);
    /** @brief Records the EKF in the background while your auton runs, then saves by itself.
     *  Needs ekf.start(false) before it, so the raw odom stays raw.
     *  @param seconds How long to record, up to 60. */
    void ekf_test(float seconds);
    /** @brief Ends the recording early and waits until it is saved. */
    void stop();

private:
    enum Test { DRIVE, TURN, EKF };
    bool start(Test test, float target, float seconds);
    static int task_entry(void* self);
    void record();
    bool save();
    std::string run_info(const std::string& run_id);

    Test test_ = DRIVE;
    float target_ = 0;
    float battery_ = 0, start_x_ = 0, start_y_ = 0, start_heading_ = 0;
    float start_forward_ = 0;           // forward tracking wheel at the start, inches
    uint32_t start_time_ = 0;
    int count_ = 0, limit_ = 0, sample_ms_ = 10;
    bool recording_ = false;
    bool busy_ = false;                 // true from the start until the file is saved
    vex::task task_;
};

extern DataLog datalog;