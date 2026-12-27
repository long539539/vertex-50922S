#include "vex.h"
#include "ekf.h"
#include "rcl-config.h"

// ------------------------------------------ NUMBERS TO TUNE ------------------------------------------

// Wheels: how many inches off is odometry after driving 24 inches? Bigger = trust the distance sensors more.
static const float WHEEL_ERROR = 0.25;

// Heading: how many degrees off is the inertial sensor after turning 360 degrees?
static const float HEADING_ERROR = 0.75;

// Distance sensors: error in inches up close, plus a fraction of the distance (0.02 = 2%).
// Bigger = trust the distance sensors less.
static const float SENSOR_ERROR = 0.35;
static const float SENSOR_ERROR_PERCENT = 0.02;

// How late distance readings arrive, in seconds.
static const float SENSOR_DELAY = 0.04;

// ------------------------------------- USUALLY LEAVE THESE ALONE -------------------------------------

static const float START_ERROR = 0.5;           // inches, how far off you might place the robot
static const float START_HEADING_ERROR = 1.0;   // degrees, same but for the angle
static const float SLIP_ERROR = 0.05;           // sideways slip in turns, only used without a sideways tracking wheel
static const float REJECT_LEVEL = 3.0;          // ignore readings this many times farther off than expected
static const float MAX_DIFFERENCE = 6.0;        // inches, always ignore readings farther off than this
static const float MAX_RANGE = 70.0;            // inches, ignore longer readings
static const float MAX_BEAM_ANGLE = 20.0;       // degrees, ignore beams that hit the wall at more of an angle than this
static const float OBSTACLE_MARGIN = 1.5;       // inches added around goals and loaders
static const float MAX_MOVE_SPEED = 12.0;       // in/s, how fast corrections move the robot's position
static const float MAX_TURN_SPEED = 3.0;        // deg/s, how fast corrections move the robot's heading
static const float MIN_ERROR = 0.12;            // inches, the EKF never claims to be more exact than this
static const float MIN_HEADING_ERROR = 0.15;    // degrees, same but for heading
static const float WALL = 70.25;                // inches from the field center to a wall
static const int LOOP_MS = 10;
static const int SENSOR_EVERY = 4;              // use the distance sensors every 4 loops (40 ms)

// -----------------------------------------------------------------------------------------------------

EkfTracking ekf;

namespace {
const float DEG = M_PI / 180.0;  // degrees to radians

float square(float v) { return v * v; }

float wrap_rad(float a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

// mikLib keeps its odometry object private. This reaches it without editing mikLib (same trick as RclTracking.cpp).
struct OdomTag {
    using type = ::odom Chassis::*;
    friend type ekf_odom_member(OdomTag);
};
template <typename Tag, typename Tag::type Member>
struct OpenMember {
    friend typename Tag::type ekf_odom_member(Tag) { return Member; }
};
template struct OpenMember<OdomTag, &Chassis::odom>;

::odom& chassis_odom() { return chassis.*ekf_odom_member(OdomTag{}); }

float sensor_facing(mik::distance_position position) {
    if (position == mik::distance_position::RIGHT_SENSOR) return 90;
    if (position == mik::distance_position::REAR_SENSOR) return 180;
    if (position == mik::distance_position::LEFT_SENSOR) return 270;
    return 0;
}

// True if a beam from (sx, sy) pointing toward (dx, dy) passes a goal, loader or line from rcl-config.cpp
bool beam_blocked(float sx, float sy, float dx, float dy) {
    for (auto* c : Circle_Obstacle::obstacleCollection()) {
        if (c->expired()) continue;
        const float along = (c->x - sx) * dx + (c->y - sy) * dy;
        if (along < 0) continue;  // behind the sensor
        const float miss = fabs((c->x - sx) * dy - (c->y - sy) * dx);
        if (miss < c->radius + OBSTACLE_MARGIN) return true;
    }
    SensorPose beam;
    beam.x = sx;
    beam.y = sy;
    beam.heading = atan2(dx, dy) / DEG;
    for (auto* l : Line_Obstacle::obstacleCollection()) {
        if (!l->expired() && l->isIntersecting(beam)) return true;
    }
    return false;
}
}  // namespace

// ---------------------------------------------- Start / stop ----------------------------------------------

void EkfTracking::start(bool move_robot) {
    stop();
    RclMain.stopTracking();  // only one of them may move the position
    move_robot_ = move_robot;
    heading_change_ = 0;
    reset_to_chassis();
    running_ = true;
    task_ = vex::task(task_entry, this);
}

void EkfTracking::stop() {
    if (!running_) return;
    running_ = false;
    task_.stop();
}

int EkfTracking::task_entry(void* self) {
    static_cast<EkfTracking*>(self)->loop();
    return 0;
}

void EkfTracking::loop() {
    int count = 0;
    uint32_t last_time = vex::timer::system();
    while (running_) {
        vex::task::sleep(LOOP_MS);
        const uint32_t now = vex::timer::system();
        const float dt = std::max<float>((now - last_time) / 1000.0, 0.001);
        last_time = now;

        predict(dt);
        if (++count >= SENSOR_EVERY) {
            count = 0;
            correct();
        }
        if (move_robot_) move_chassis(dt);
        remember_chassis();
    }
}

void EkfTracking::reset_to_chassis() {
    x_ = chassis.get_X_position();
    y_ = chassis.get_Y_position();
    h_ = last_heading_ = chassis.get_absolute_heading() * DEG;
    last_forward_ = chassis.get_forward_tracker_position();
    last_sideways_ = chassis.get_sideways_tracker_position();
    vx_ = vy_ = vh_ = 0;
    for (int r = 0; r < 3; r++) {
        for (int c = 0; c < 3; c++) P_[r][c] = 0;
    }
    P_[0][0] = P_[1][1] = square(START_ERROR);
    P_[2][2] = square(START_HEADING_ERROR * DEG);
    remember_chassis();
}

void EkfTracking::remember_chassis() {
    last_chassis_x_ = chassis.get_X_position();
    last_chassis_y_ = chassis.get_Y_position();
}

// ----------------------------- Step 1: move the estimate with the wheels -----------------------------

void EkfTracking::predict(float dt) {
    const ::odom& od = chassis_odom();
    const float forward_now = chassis.get_forward_tracker_position();
    const float sideways_now = chassis.get_sideways_tracker_position();
    const float heading_now = chassis.get_absolute_heading() * DEG;

    const float turn = wrap_rad(heading_now - last_heading_);
    const float forward = forward_now - last_forward_ + od.forward_tracker_center_distance * turn;
    const float sideways = sideways_now - last_sideways_ + od.sideways_tracker_center_distance * turn;
    last_forward_ = forward_now;
    last_sideways_ = sideways_now;
    last_heading_ = heading_now;

    const float mid = h_ + turn / 2;
    const float s = sin(mid), c = cos(mid);
    const float dx = forward * s + sideways * c;
    const float dy = forward * c - sideways * s;

    // set_coordinates() and reset_axis() zero the wheels and move the position. If mikLib's own odometry
    // disagrees with ours by more than timing can explain, one of those just ran: start over from there.
    const float chassis_dx = chassis.get_X_position() - last_chassis_x_;
    const float chassis_dy = chassis.get_Y_position() - last_chassis_y_;
    const float mismatch = hypot(chassis_dx - dx, chassis_dy - dy);
    const float allowed = 0.3 + 2.5 * dt * hypot(vx_, vy_);
    if (mismatch > allowed || fabs(turn) > 20 * DEG) {
        reset_to_chassis();
        return;
    }

    x_ += dx;
    y_ += dy;
    h_ = wrap_rad(h_ + turn);
    vx_ = 0.7 * vx_ + 0.3 * dx / dt;
    vy_ = 0.7 * vy_ + 0.3 * dy / dt;
    vh_ = 0.7 * vh_ + 0.3 * turn / dt;

    // Being wrong about the heading makes X and Y more wrong the farther we drive: P = F * P * F'
    const float fx = dy, fy = -dx;
    for (int i = 0; i < 3; i++) {
        P_[0][i] += fx * P_[2][i];
        P_[1][i] += fy * P_[2][i];
    }
    for (int i = 0; i < 3; i++) {
        P_[i][0] += fx * P_[i][2];
        P_[i][1] += fy * P_[i][2];
    }

    // Driving and turning add error
    const float wheel = square(WHEEL_ERROR) / 24.0;
    const float forward_var = wheel * fabs(forward);
    const float sideways_var = chassis.sideways_tracker_used
        ? wheel * (fabs(sideways) + 0.1 * fabs(forward))
        : square(SLIP_ERROR) * fabs(forward) * fabs(vh_) + 0.1 * forward_var;
    P_[0][0] += forward_var * s * s + sideways_var * c * c;
    P_[1][1] += forward_var * c * c + sideways_var * s * s;
    P_[0][1] += (forward_var - sideways_var) * s * c;
    P_[1][0] = P_[0][1];
    P_[2][2] += square(HEADING_ERROR * DEG) / (2 * M_PI) * fabs(turn) + square(0.02 * DEG) * dt;
}

// --------------------------- Step 2: correct it with the distance sensors ---------------------------

void EkfTracking::correct() {
    std::vector<mik::distance>& list = chassis.reset_sensors.get_distance_sensors();
    for (size_t i = 0; i < list.size() && i < (size_t)max_sensors; i++) {
        EkfSensorInfo& info = sensors[i];
        info.state = '-';
        info.reading = info.expected = 0;
        mik::distance& d = list[i];
        if (!d.installed() || !d.isObjectDetected()) continue;

        info.reading = d.objectDistance(vex::inches);
        if (info.reading <= 0.8 || info.reading > MAX_RANGE) {
            info.state = 'F';
            continue;
        }
        correct_from_wall(info.reading, d.x_center_offset(), d.y_center_offset(), sensor_facing(d.position()) * DEG, info);
    }
}

void EkfTracking::correct_from_wall(float reading, float mount_x, float mount_y, float facing, EkfSensorInfo& info) {
    // Where the sensor is on the field and which way it points
    const float s = sin(h_), c = cos(h_);
    const float arm_x = mount_x * c + mount_y * s;
    const float arm_y = -mount_x * s + mount_y * c;
    const float sx = x_ + arm_x, sy = y_ + arm_y;
    const float dx = sin(h_ + facing), dy = cos(h_ + facing);

    // Distance to the wall it points at
    const float to_x_wall = fabs(dx) > 1e-4 ? ((dx > 0 ? WALL : -WALL) - sx) / dx : 1e6;
    const float to_y_wall = fabs(dy) > 1e-4 ? ((dy > 0 ? WALL : -WALL) - sy) / dy : 1e6;
    const bool x_wall = to_x_wall < to_y_wall;
    const float range = x_wall ? to_x_wall : to_y_wall;
    const float square_to_wall = x_wall ? dx : dy;
    info.expected = range;
    if (range <= 0) return;

    if (fabs(square_to_wall) < cos(MAX_BEAM_ANGLE * DEG)) { info.state = 'A'; return; }
    if (beam_blocked(sx, sy, dx, dy)) { info.state = 'B'; return; }

    // How the expected reading changes when x, y or heading changes
    float H[3] = {0, 0, 0};
    if (x_wall) {
        H[0] = -1 / dx;
        H[2] = -(arm_y + range * dy) / dx;
    } else {
        H[1] = -1 / dy;
        H[2] = (arm_x + range * dx) / dy;
    }

    // The reading is a little old, so expect what the sensor saw back then
    const float change_speed = H[0] * vx_ + H[1] * vy_ + H[2] * vh_;
    info.expected = range - change_speed * SENSOR_DELAY;
    const float difference = reading - info.expected;

    float PH[3];
    for (int i = 0; i < 3; i++) PH[i] = P_[i][0] * H[0] + P_[i][1] * H[1] + P_[i][2] * H[2];
    const float sensor_error = SENSOR_ERROR + SENSOR_ERROR_PERCENT * range + 0.5 * SENSOR_DELAY * fabs(change_speed);
    const float total = H[0] * PH[0] + H[1] * PH[1] + H[2] * PH[2] + square(sensor_error);

    // Something is in the way, or the reading makes no sense
    if (fabs(difference) > MAX_DIFFERENCE || square(difference) > square(REJECT_LEVEL) * total) {
        info.state = 'R';
        return;
    }

    // Move the estimate toward the reading, more when the EKF is unsure and less when the sensor is noisy
    const float gain[3] = {PH[0] / total, PH[1] / total, PH[2] / total};
    x_ += gain[0] * difference;
    y_ += gain[1] * difference;
    h_ = wrap_rad(h_ + gain[2] * difference);
    heading_change_ += gain[2] * difference / DEG;
    for (int r = 0; r < 3; r++) {
        for (int k = r; k < 3; k++) {
            P_[r][k] -= gain[r] * PH[k];
            P_[k][r] = P_[r][k];
        }
    }
    P_[0][0] = std::max(P_[0][0], square(MIN_ERROR));
    P_[1][1] = std::max(P_[1][1], square(MIN_ERROR));
    P_[2][2] = std::max(P_[2][2], square(MIN_HEADING_ERROR * DEG));
    info.state = 'U';
}

// ----------------------------- Step 3: give the corrected position to mikLib -----------------------------

void EkfTracking::move_chassis(float dt) {
    // Slide toward the estimate instead of jumping, so motions stay smooth
    ::odom& od = chassis_odom();
    const float dx = x_ - od.position.x, dy = y_ - od.position.y;
    const float distance = hypot(dx, dy);
    const float part = distance > MAX_MOVE_SPEED * dt ? MAX_MOVE_SPEED * dt / distance : 1;
    od.position.x += dx * part;
    od.position.y += dy * part;

    const float turn = wrap_rad(h_ - chassis.get_absolute_heading() * DEG) / DEG;
    if (fabs(turn) > 0.05) {
        chassis.set_heading(chassis.get_rotation() + clamp(turn, -MAX_TURN_SPEED * dt, MAX_TURN_SPEED * dt));
        last_heading_ = chassis.get_absolute_heading() * DEG;  // this was us, not the robot turning
    }
}

// ----------------------------------------------- Read-outs -----------------------------------------------

float EkfTracking::heading() const {
    const float deg = h_ / DEG;
    return deg < 0 ? deg + 360 : deg;
}
float EkfTracking::x_error() const { return sqrt(P_[0][0]); }
float EkfTracking::y_error() const { return sqrt(P_[1][1]); }
float EkfTracking::heading_change() const { return heading_change_; }

static std::string ekf_sensor_line(int i) {
    const EkfSensorInfo& s = ekf.sensors[i];
    return std::string(1, s.state) + "  reads " + to_string_float(s.reading, 1, false) +
           "  expects " + to_string_float(s.expected, 1, false) + "     ";
}

void show_ekf_screen() {
    console_scr->reset();
    UI_select_scr(console_scr->get_console_screen());

    console_scr->add("Robot: ", []() {
        return "X " + to_string_float(chassis.get_X_position(), 2, false) +
               "  Y " + to_string_float(chassis.get_Y_position(), 2, false) +
               "  H " + to_string_float(chassis.get_absolute_heading(), 1, false) + "    ";
    });
    console_scr->add("EKF:   ", []() {
        return "X " + to_string_float(ekf.x(), 2, false) + "  Y " + to_string_float(ekf.y(), 2, false) +
               "  H " + to_string_float(ekf.heading(), 1, false) + "    ";
    });
    console_scr->add("Unsure: ", []() {
        return "X " + to_string_float(ekf.x_error(), 2, false) + "  Y " + to_string_float(ekf.y_error(), 2, false) +
               "  turned " + to_string_float(ekf.heading_change(), 1, false) + "    ";
    });
    // Same order as the distance sensors in robot-config.cpp
    console_scr->add("Rear:  ", []() { return ekf_sensor_line(0); });
    console_scr->add("Left:  ", []() { return ekf_sensor_line(1); });
    console_scr->add("Right: ", []() { return ekf_sensor_line(2); });
}