#include "vex.h"
#include "ekf.h"
#include "datalog.h"

DataLog datalog;

namespace {
const int PID_SAMPLE_MS = 10;     // drive and turn tests: 100 rows per second, same speed as the PID
const int EKF_SAMPLE_MS = 20;     // EKF test: 50 rows per second
const int MAX_ROWS = 3000;        // 60 seconds of EKF test
const int AFTER_MOVE_MS = 500;    // keep recording after the move, to see the robot settle

const char* TEST_NAMES[] = {"drive", "turn", "ekf"};
const char* HEADERS[] = {
    "time_ms,target_distance_in,actual_distance_in,drive_error_in,drive_output_volt,"
    "x_position_in,y_position_in,heading_deg\n",

    "time_ms,target_heading_deg,actual_heading_deg,turn_error_deg,turn_output_volt,angular_velocity\n",

    "time_ms,raw_odom_x,raw_odom_y,raw_odom_heading,ekf_x,ekf_y,ekf_heading,"
    "ekf_x_error,ekf_y_error,ekf_heading_change,"
    "rear_sensor_reading,rear_sensor_state,left_sensor_reading,left_sensor_state,"
    "right_sensor_reading,right_sensor_state\n"};

struct Row {
    int time;
    float values[9];              // the number columns after time_ms, in the same order as the header
    float rotation;               // total degrees turned, used for angular_velocity
    float readings[3];            // rear, left, right: same order as robot-config.cpp
    char states[3];
};
Row rows[MAX_ROWS];

// mikLib keeps its PID private. This reads it without editing mikLib (same trick as ekf.cpp).
struct LogPidTag {
    using type = PID Chassis::*;
    friend type log_pid_member(LogPidTag);
};
template <typename Tag, typename Tag::type Member>
struct OpenLogPid {
    friend typename Tag::type log_pid_member(Tag) { return Member; }
};
template struct OpenLogPid<LogPidTag, &Chassis::pid>;

// The voltage the PID asks for right now, after mikLib's max voltage. 0 when the move is over.
float pid_volts(float max_voltage) {
    if (!chassis.motion_running) return 0;
    const PID& pid = chassis.*log_pid_member(LogPidTag{});
    return clamp(pid.output, -max_voltage, max_voltage);
}

std::string number(float value, int decimals = 2) { return to_string_float(value, decimals, false); }

// Example: P1.5 I0.02 D18 S3   (S = startI)
std::string pid_name(float p, float i, float d, float starti) {
    return "P" + to_string_float(p) + " I" + to_string_float(i) +
           " D" + to_string_float(d) + " S" + to_string_float(starti);
}

// Degrees per second, clockwise = positive. Uses the rows just before and after, so it is not jumpy.
float angular_velocity(int i, int count) {
    const Row& before = rows[std::max(i - 2, 0)];
    const Row& after = rows[std::min(i + 2, count - 1)];
    if (after.time <= before.time) return 0;
    return (after.rotation - before.rotation) * 1000 / (after.time - before.time);
}
}  // namespace

void DataLog::drive_test(float inches) {
    if (!start(DRIVE, inches, 30)) return;
    chassis.drive_distance(inches);
    vex::task::sleep(AFTER_MOVE_MS);
    stop();
}

void DataLog::turn_test(float heading) {
    if (!start(TURN, heading, 30)) return;
    chassis.turn_to_angle(heading);
    vex::task::sleep(AFTER_MOVE_MS);
    stop();
}

void DataLog::ekf_test(float seconds) { start(EKF, 0, seconds); }

void DataLog::stop() {
    recording_ = false;
    while (busy_) vex::task::sleep(10);
}

bool DataLog::start(Test test, float target, float seconds) {
    stop();  // if another test is still recording, save it first
    if (!Brain.SDcard.isInserted()) {
        Controller.rumble("-");
        return false;
    }
    test_ = test;
    target_ = target;
    battery_ = Brain.Battery.voltage(volt);
    start_x_ = chassis.get_X_position();
    start_y_ = chassis.get_Y_position();
    start_heading_ = chassis.get_absolute_heading();
    start_forward_ = chassis.get_forward_tracker_position();
    start_time_ = vex::timer::system();
    sample_ms_ = (test == EKF) ? EKF_SAMPLE_MS : PID_SAMPLE_MS;
    limit_ = clamp(seconds * 1000 / sample_ms_, 1, MAX_ROWS);
    count_ = 0;
    recording_ = busy_ = true;
    task_ = vex::task(task_entry, this);
    return true;
}

int DataLog::task_entry(void* self) {
    DataLog& log = *static_cast<DataLog*>(self);
    while (log.recording_ && log.count_ < log.limit_) {
        log.record();
        vex::task::sleep(log.sample_ms_);
    }
    log.recording_ = false;
    const bool saved = log.save();
    log.busy_ = false;
    Controller.rumble(saved ? ".." : "-");
    return 0;
}

void DataLog::record() {
    Row& r = rows[count_++];
    r = Row{};
    r.time = vex::timer::system() - start_time_;
    r.rotation = chassis.get_rotation();
    const float x = chassis.get_X_position();
    const float y = chassis.get_Y_position();
    const float heading = chassis.get_absolute_heading();

    if (test_ == DRIVE) {
        const float actual = chassis.get_forward_tracker_position() - start_forward_;
        const float volts = pid_volts(chassis.drive_distance_params_buffer.max_voltage);
        const float values[] = {target_, actual, target_ - actual, volts, x, y, heading};
        std::copy(std::begin(values), std::end(values), r.values);
    } else if (test_ == TURN) {
        const float error = reduce_negative_180_to_180(target_ - heading);
        const float volts = pid_volts(chassis.turn_params_buffer.max_voltage);
        const float values[] = {target_, heading, error, volts};
        std::copy(std::begin(values), std::end(values), r.values);
    } else {
        const float values[] = {x, y, heading, ekf.x(), ekf.y(), ekf.heading(),
                                ekf.x_error(), ekf.y_error(), ekf.heading_change()};
        std::copy(std::begin(values), std::end(values), r.values);
        for (int i = 0; i < 3; i++) {
            r.readings[i] = ekf.sensors[i].reading;
            r.states[i] = ekf.sensors[i].state;
        }
    }
}

// The once-per-run block at the top of the file
std::string DataLog::run_info(const std::string& run_id) {
    const std::string drive_pid = pid_name(constants.drive_kp, constants.drive_ki, constants.drive_kd, constants.drive_starti);
    const std::string turn_pid = pid_name(constants.turn_kp, constants.turn_ki, constants.turn_kd, constants.turn_starti);
    std::string target = number(target_), pid_version = drive_pid;
    if (test_ == TURN) pid_version = turn_pid;
    if (test_ == EKF) {
        target = "none";
        pid_version = "drive " + drive_pid + " / turn " + turn_pid;
    }
    return "run_id,test_type,target,battery_voltage,pid_version,start_x,start_y,start_heading\n" +
           run_id + "," + TEST_NAMES[test_] + "," + target + "," + number(battery_) + "," + pid_version + "," +
           number(start_x_) + "," + number(start_y_) + "," + number(start_heading_) + "\n\n";
}

bool DataLog::save() {
    // First free name: drive1, drive2, ...
    std::string run_id, file;
    for (int i = 1; i < 1000; i++) {
        run_id = TEST_NAMES[test_] + to_string(i);
        file = run_id + ".csv";
        if (!Brain.SDcard.exists(file.c_str())) break;
    }

    const int value_count = (test_ == DRIVE) ? 7 : (test_ == TURN) ? 4 : 9;
    std::string text = run_info(run_id) + HEADERS[test_];
    bool first = true;
    for (int i = 0; i < count_; i++) {
        const Row& r = rows[i];
        text += to_string(r.time);
        for (int v = 0; v < value_count; v++) text += "," + number(r.values[v]);
        if (test_ == TURN) text += "," + number(angular_velocity(i, count_), 1);
        if (test_ == EKF) {
            for (int s = 0; s < 3; s++) {
                text += "," + (r.states[s] == '-' ? std::string() : number(r.readings[s])) + "," + r.states[s];
            }
        }
        text += "\n";

        // Write in small pieces so the rest of the robot code keeps running in between
        if (text.size() < 4000 && i < count_ - 1) continue;
        uint8_t* data = reinterpret_cast<uint8_t*>(&text[0]);
        const int32_t written = first ? Brain.SDcard.savefile(file.c_str(), data, text.size())
                                      : Brain.SDcard.appendfile(file.c_str(), data, text.size());
        if (written <= 0) return false;
        first = false;
        text.clear();
        vex::task::sleep(10);
    }
    return true;
}