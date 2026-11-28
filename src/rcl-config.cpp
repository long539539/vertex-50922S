#include "vex.h"
#include "rcl-config.h"

// RCL Tracking setup. See include/RclTracking.h for what each part does.
// All positions are real field coordinates in inches: field center (0, 0), walls at +-70.25.

// Distance sensors. Put in the real ports. PORT0 = not plugged in, RCL skips it.
vex::distance rear_dist(PORT8);
vex::distance left_dist(PORT9);
vex::distance right_dist(PORT10);

// RclSensor(&sensor, x offset, y offset, facing, angle tolerance)
//   x offset:  inches right of the tracking center (left is negative)
//   y offset:  inches in front of the tracking center (behind is negative)
//   facing:    0 = front, 90 = right, 180 = back, 270 = left
//   angle tolerance: only use the sensor while its beam is within this many degrees of square to a wall
// The offsets below are placeholders: measure each sensor on the robot, or use mikLib's "Reset Offsets" button.
RclSensor rear_rcl(&rear_dist, 0.5, 0.25, 180.0, 15.0);   // re-measure if the sensor moved: behind center = negative y
RclSensor left_rcl(&left_dist, -4.8, -4.25, 270.0, 15.0);
RclSensor right_rcl(&right_dist, 4.8, -4.25, 90.0, 15.0);

// RclTracking(&chassis, updates per second, auto sync, min delta, max delta, max delta from odom,
//             max sync speed in/s, min pause ms, max range in, smoothing samples)
// The last two aren't in the original RCL (0 = off). For rear + left + right, 50.0, 5 was most accurate in testing:
// it ignores long, noisy readings and uses the median of the last 5 corrections. For front + left + right, use 0, 0.
RclTracking RclMain(&chassis, 25, true, 0.5, 4.0, 10.0, 3.0, 20, 50.0, 5);

// Obstacles: sensor beams that pass through these are ignored. Add your game's field elements that sit
// between the robot and a wall, in field coordinates.
//   Circle_Obstacle goal(x, y, radius);
//   Line_Obstacle structure(x1, y1, x2, y2);
//   Line_Obstacle::addPolygonObstacle({{x1, y1}, {x2, y2}, {x3, y3}});
//
// Optional: ignore everything across the field's center line, like the original RCL example does in autonomous.
// Line_Obstacle disableLine(0, FIELD_NEG_HALF_LENGTH, 0, FIELD_HALF_LENGTH);

// Goals: Circle_Obstacle(x, y, radius)
Circle_Obstacle center_goal(0, 0, 7.95);

Circle_Obstacle red_goal_left(-47, -23.5, 7.95);
Circle_Obstacle red_goal_right(-23.5, -47, 7.95);
Circle_Obstacle blue_goal_left(47, 23.5, 7.95);
Circle_Obstacle blue_goal_right(23.5, 47, 7.95);

Circle_Obstacle neutral_goal_redLeft(-47, 23.5, 7.95);
Circle_Obstacle neutral_goal_redRight(23.5, -47, 7.95);
Circle_Obstacle neutral_goal_blueLeft(47, -23.5, 7.95);
Circle_Obstacle neutral_goal_blueRight(-23.5, 47, 7.95);

// Loaders, against the walls
Circle_Obstacle loader_redRight(-68.13, -58.8, 3.74);
Circle_Obstacle loader_redLeft(-68.13, 58.8, 3.74);
Circle_Obstacle loader_blueRight(68.13, 58.8, 3.74);
Circle_Obstacle loader_blueLeft(68.13, -58.8, 3.74);
