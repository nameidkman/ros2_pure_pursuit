#include "pure_pursuit.hpp"

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include <Eigen/Eigen>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;
using std::placeholders::_1;

PurePursuit::PurePursuit() : Node("pure_pursuit_node") {
  // initialise parameters
  this->declare_parameter(
      "waypoints_path",
      "~/ros2_ws/Raceline-Optimization/inputs/tracks/Hockenheim_map.csv");
  this->declare_parameter("odom_topic", "/ego_racecar/odom");
  this->declare_parameter("car_refFrame", "ego_racecar/base_link");
  this->declare_parameter("drive_topic", "/drive");
  this->declare_parameter("rviz_current_waypoint_topic", "/current_waypoint");
  this->declare_parameter("rviz_lookahead_waypoint_topic",
                          "/lookahead_waypoint");
  this->declare_parameter("global_refFrame", "map");
  this->declare_parameter("min_lookahead", 0.5);
  this->declare_parameter("max_lookahead", 1.0);
  this->declare_parameter("lookahead_ratio", 8.0);
  this->declare_parameter("K_p", 0.5);
  this->declare_parameter("steering_limit", 25.0);
  this->declare_parameter("velocity_percentage", 0.6);

  // Default Values
  waypoints_path = this->get_parameter("waypoints_path").as_string();
  odom_topic = this->get_parameter("odom_topic").as_string();
  car_refFrame = this->get_parameter("car_refFrame").as_string();
  drive_topic = this->get_parameter("drive_topic").as_string();
  rviz_current_waypoint_topic =
      this->get_parameter("rviz_current_waypoint_topic").as_string();
  rviz_lookahead_waypoint_topic =
      this->get_parameter("rviz_lookahead_waypoint_topic").as_string();
  global_refFrame = this->get_parameter("global_refFrame").as_string();
  min_lookahead = this->get_parameter("min_lookahead").as_double();
  max_lookahead = this->get_parameter("max_lookahead").as_double();
  lookahead_ratio = this->get_parameter("lookahead_ratio").as_double();
  K_p = this->get_parameter("K_p").as_double();
  steering_limit = this->get_parameter("steering_limit").as_double();
  velocity_percentage = this->get_parameter("velocity_percentage").as_double();

  // subscripting
  subscription_odom = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, 25, std::bind(&PurePursuit::odom_callback, this, _1));
  timer_ = this->create_wall_timer(
      2000ms, std::bind(&PurePursuit::timer_callback, this));

  // for publishing the data to drive_topic
  publisher_drive =
      this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
          drive_topic, 25);
  vis_current_point_pub =
      this->create_publisher<visualization_msgs::msg::Marker>(
          rviz_current_waypoint_topic, 10);
  vis_lookahead_point_pub =
      this->create_publisher<visualization_msgs::msg::Marker>(
          rviz_lookahead_waypoint_topic, 10);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
  transform_listener_ =
      std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  RCLCPP_INFO(this->get_logger(), "Pure pursuit node has been launched");

  load_waypoints();
}

// converting from rad to degrees
double PurePursuit::to_degrees(double radians) {
  return radians * 180.0 / M_PI;
}

// for converting to radians
double PurePursuit::to_radians(double degrees) {
  return degrees * M_PI / 180.0;
}

// for finding the distance between the two point
// basically for different things like interpolating to circle and other
// different things like that
double PurePursuit::p2pdist(double &x1, double &x2, double &y1, double &y2) {
  return std::sqrt(std::pow((x2 - x1), 2) + std::pow((y2 - y1), 2));
}

// inorder to laod the waypoint and then basically sending the waypoint back
// into the waypoints object the main way that have this structured is
// x_m: waypoints x coordinate
// y_m: waypoints y coordinate
// w_tr_right_m: right track width in meter for how you should be from the right
// side w_tr_left_m: left track width in meter for how far you should be from
// the left side
void PurePursuit::load_waypoints() {
  // Expand leading '~/' because std::ifstream does not expand tilde paths
  if (!waypoints_path.empty() && waypoints_path[0] == '~') {
    const char *home = std::getenv("HOME");
    if (home != nullptr) {
      waypoints_path = std::string(home) + waypoints_path.substr(1);
    }
  }

  if (csvFile_waypoints.is_open()) {
    csvFile_waypoints.close();
  }
  csvFile_waypoints.open(waypoints_path, std::ios::in);

  if (!csvFile_waypoints.is_open()) {
    RCLCPP_ERROR(this->get_logger(), "Cannot Open CSV File: %s",
                 waypoints_path.c_str());
    return;
  }

  RCLCPP_INFO(this->get_logger(), "CSV File Opened: %s",
              waypoints_path.c_str());

  waypoints.X.clear();
  waypoints.Y.clear();
  waypoints.V.clear();

  std::string line;
  while (std::getline(csvFile_waypoints, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    // setting the param for reading the file
    std::stringstream s(line);
    std::string word;
    double x_val = 0.0;
    double y_val = 0.0;
    double v_val = 0.0;
    bool has_x = false;
    bool has_y = false;
    int j = 0;
    bool row_valid = true;

    while (std::getline(s, word, ',')) {
      // Trim leading/trailing whitespace
      size_t first = word.find_first_not_of(" \t\r\n");
      if (first == std::string::npos) {
        j++;
        continue;
      }
      size_t last = word.find_last_not_of(" \t\r\n");
      word = word.substr(first, (last - first + 1));

      try {
        // converting the input from string to double
        double val = std::stod(word);
        if (j == 0) {
          x_val = val;
          has_x = true;
        } else if (j == 1) {
          y_val = val;
          has_y = true;
        } else if (j == 2) {
          v_val = val;
        }
      } catch (const std::exception &) {
        // Skip header rows or non-numeric columns
        if (j < 2) {
          row_valid = false;
          break;
        }
      }
      j++;
    }
    // pushing back the value if we were able to get all of them in
    if (row_valid && has_x && has_y) {
      waypoints.X.push_back(x_val);
      waypoints.Y.push_back(y_val);
      waypoints.V.push_back(v_val);
    }
  }

  csvFile_waypoints.close();
  num_waypoints = static_cast<int>(waypoints.X.size());
  RCLCPP_INFO(this->get_logger(), "Finished loading %d waypoints from %s",
              num_waypoints, waypoints_path.c_str());

  if (num_waypoints > 1) {
    double average_dist_between_waypoints = 0.0;
    // for finding the average distance between waypoint cuz well we need that
    // for interpolation
    for (int i = 0; i < num_waypoints - 1; i++) {
      average_dist_between_waypoints +=
          p2pdist(waypoints.X[i], waypoints.X[i + 1], waypoints.Y[i],
                  waypoints.Y[i + 1]);
    }
    average_dist_between_waypoints /= (num_waypoints - 1);
    RCLCPP_INFO(this->get_logger(), "Average distance between waypoints: %f",
                average_dist_between_waypoints);
  }
}

// lookahead used inorder to load the waypoints and then from there you are
// going to load then next waypoint so that we can get the next moving point to
// where we need to go
void PurePursuit::visualize_lookahead_point(Eigen::Vector3d &point) {
  auto marker = visualization_msgs::msg::Marker();
  marker.header.frame_id = global_refFrame;
  marker.header.stamp = this->get_clock()->now();
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.25;
  marker.scale.y = 0.25;
  marker.scale.z = 0.25;
  marker.color.a = 1.0;
  marker.color.r = 1.0;
  marker.pose.position.x = point(0);
  marker.pose.position.y = point(1);
  marker.id = 1;
  vis_lookahead_point_pub->publish(marker);
}

// current position
void PurePursuit::visualize_current_point(Eigen::Vector3d &point) {
  auto marker = visualization_msgs::msg::Marker();
  marker.header.frame_id = global_refFrame;
  marker.header.stamp = this->get_clock()->now();
  marker.type = visualization_msgs::msg::Marker::SPHERE;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.scale.x = 0.25;
  marker.scale.y = 0.25;
  marker.scale.z = 0.25;
  marker.color.a = 1.0;
  marker.color.b = 1.0;
  marker.pose.position.x = point(0);
  marker.pose.position.y = point(1);
  marker.id = 1;
  vis_current_point_pub->publish(marker);
}
/*
 * old not working code for getting the waypoint the main issue which i was
encountring was
 * that it wasnt loading the next point meaning that it was only doing the first
point
 * and then getting stuck at that
 * what was happening is that hte speed was getting stuck at 0.63 at 25 the
 * reason was that the fucntion was pickign the farthest point within the
 * lookahead radius and main cuz the lower bound for the lookahead was 2.0
 *  and there was no working point it will jsut fail and keep getting stuck
void PurePursuit::get_waypoint() {
    if (num_waypoints <= 0) {
        return;
    }

    if (waypoints.index < 0 || waypoints.index >= num_waypoints) {
        waypoints.index = 0;
    }

    // Main logic: Search within the next 500 points
    double longest_distance = 0.0;
    int final_i = -1;
    int start = waypoints.index;
    int window = std::min(500, num_waypoints);
    int end = (start + window) % num_waypoints;

    // Lookahead needs to be between min_lookahead and max_lookahead
    double lookahead = std::min(std::max(min_lookahead, max_lookahead *
curr_velocity / lookahead_ratio), max_lookahead);

    if (end < start) {  // If we need to loop around
        for (int i = start; i < num_waypoints; i++) {
            double dist = p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i],
y_car_world); if (dist <= lookahead && dist >= longest_distance) {
                longest_distance = dist;
                final_i = i;
            }
        }
        for (int i = 0; i < end; i++) {
            double dist = p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i],
y_car_world); if (dist <= lookahead && dist >= longest_distance) {
                longest_distance = dist;
                final_i = i;
            }
        }
    } else {
        for (int i = start; i < end; i++) {
            double dist = p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i],
y_car_world); if (dist <= lookahead && dist >= longest_distance) {
                longest_distance = dist;
                final_i = i;
            }
        }
    }

    if (final_i == -1) {  // if we haven't found anything, search from the
beginning final_i = 0; for (int i = 0; i < num_waypoints; i++) { double dist =
p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i], y_car_world); if (dist <=
lookahead && dist >= longest_distance) { longest_distance = dist; final_i = i;
            }
        }
    }

    // Find the closest point to the car, and use the velocity index for that
    double shortest_distance = p2pdist(waypoints.X[0], x_car_world,
waypoints.Y[0], y_car_world); int velocity_i = 0; for (int i = 1; i <
num_waypoints; i++) { double dist = p2pdist(waypoints.X[i], x_car_world,
waypoints.Y[i], y_car_world); if (dist <= shortest_distance) { shortest_distance
= dist; velocity_i = i;
        }
    }

    waypoints.index = final_i;
    waypoints.velocity_index = velocity_i;
}
*/

// fixed up version for the waypoitn
// fixing the thing basically finding the closest point then walking forward
// untill reaching the next point so meaning that it will just keep doing the
// and never the last one
void PurePursuit::get_waypoint() {
  if (num_waypoints <= 0)
    return;

  double lookahead = std::min(
      std::max(min_lookahead, max_lookahead * curr_velocity / lookahead_ratio),
      max_lookahead);

  // closest point to the car
  int closest = 0;
  double best = std::numeric_limits<double>::max();
  for (int i = 0; i < num_waypoints; i++) {
    double d =
        p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i], y_car_world);
    if (d < best) {
      best = d;
      closest = i;
    }
  }

  // walk forward until we're at least `lookahead` away
  int final_i = closest;
  for (int k = 0; k < num_waypoints; k++) {
    int i = (closest + k) % num_waypoints;
    if (p2pdist(waypoints.X[i], x_car_world, waypoints.Y[i], y_car_world) >=
        lookahead) {
      final_i = i;
      break;
    }
  }

  waypoints.index = final_i;
  waypoints.velocity_index = closest;
}

// for converting a 3x3 rotation matrix meaning
// for basically chaning the coordinate frame (the world map)
// into the coordinate frame for the rover meaning the vehicle/base_link
// using hte standar right handed coordinate
// (x = forward, y = left, z = up)
// multiple the vector by rotation_m we ar eable to produce
// [x_out, y_out, z_out]^T using a column dot product
void PurePursuit::quat_to_rot(double q0, double q1, double q2, double q3) {
  // these are for the [x_out]
  double r00 = 2.0 * (q0 * q0 + q1 * q1) - 1.0; // for sclaing x into x_out at
                                                // zero the rotation is 1

  double r01 = 2.0 * (q1 * q2 - q0 * q3); // mixes input y into x_out. turning
                                          // left shifts a lateral y offset

  double r02 = 2.0 * (q1 * q3 + q0 * q2); // mixing the z into x_out. basically
                                          // zero on flat groudn and non-zero
                                          // during pithc or roal
  // for the y_out
  double r10 =
      2.0 *
      (q1 * q2 + q0 * q3); // adding the x into the y_out on flat groudn with
                           // on flat groudn turns left while a waypoint sits
  double r11 = 2.0 * (q0 * q0 + q2 * q2) - 1.0; // for y_out
  double r12 = 2.0 * (q2 * q3 - q0 * q1);       // mixes the z out

  // [z_out]
  double r20 =
      2.0 * (q1 * q3 - q0 * q2); // mixing x into z_out. for climbing or diving
  double r21 =
      2.0 *
      (q2 * q3 + q0 * q1); // mixing y into basically zero on flat non
                           // zero when rolled left or right(banking/camber)

  double r22 = 2.0 * (q0 * q0 + q3 * q3) - 1.0; // for the z_out

  rotation_m << r00, r01, r02, r10, r11, r12, r20, r21, r22;
}

// doing hte interpotation for the waypoitn so that we know where we would need
// to go next you take the value in from the waypoint using a certain lokahead
// distance and then from there you are going to interpolate it into the curve
// so that we are base to get an easy as curve which we are going to have to
// follow
void PurePursuit::transformandinterp_waypoint() {
  if (num_waypoints <= 0) {
    return;
  }

  waypoints.lookahead_point_world << waypoints.X[waypoints.index],
      waypoints.Y[waypoints.index], 0.0;
  waypoints.current_point_world << waypoints.X[waypoints.velocity_index],
      waypoints.Y[waypoints.velocity_index], 0.0;

  visualize_lookahead_point(waypoints.lookahead_point_world);
  visualize_current_point(waypoints.current_point_world);

  geometry_msgs::msg::TransformStamped transformStamped;
  try {
    transformStamped = tf_buffer_->lookupTransform(
        car_refFrame, global_refFrame, tf2::TimePointZero);
  } catch (tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Could not transform: %s", ex.what());
    return;
  }

  // converting to eigen vectors
  Eigen::Vector3d translation_v(transformStamped.transform.translation.x,
                                transformStamped.transform.translation.y,
                                transformStamped.transform.translation.z);
  // doing the transformation
  quat_to_rot(transformStamped.transform.rotation.w,
              transformStamped.transform.rotation.x,
              transformStamped.transform.rotation.y,
              transformStamped.transform.rotation.z);

  waypoints.lookahead_point_car =
      (rotation_m * waypoints.lookahead_point_world) + translation_v;
}

// for the stearing cmd basically uses the r = \frac{L^2}{2|y|}
// to calculate the curvature and what is the angle which we would need to go to
double PurePursuit::p_controller() {
  double r = waypoints.lookahead_point_car.norm();
  if (r < 1e-6) {
    return 0.0;
  }
  double y = waypoints.lookahead_point_car(1);
  return K_p * 2.0 * y / std::pow(r, 2);
}

// getttin ghte velocity at which we woudl need to going
// @param: double steeringing_angle
//         used basically so that you are able to tell what speed you need to go
//         at depending on what the angle is
//  if the abs_angle is greater that 0 and then is smalle than 10 meaning most
//  like on a straight then we are going to multiple so that we are able to get
//  extra distance
double PurePursuit::get_velocity(double steering_angle) {
  double velocity = 0.0;

  if (waypoints.velocity_index >= 0 &&
      waypoints.velocity_index < static_cast<int>(waypoints.V.size()) &&
      waypoints.V[waypoints.velocity_index] > 0.0) {
    velocity = waypoints.V[waypoints.velocity_index] * velocity_percentage;
  } else { // For waypoints loaded without velocity profiles
    double abs_angle = std::abs(steering_angle);
    if (abs_angle >= to_radians(0.0) && abs_angle < to_radians(10.0)) {
      velocity = 6.0 * velocity_percentage;
    } else if (abs_angle >= to_radians(10.0) && abs_angle <= to_radians(20.0)) {
      velocity = 2.5 * velocity_percentage;
    } else {
      velocity = 2.0 * velocity_percentage;
    }
  }

  return velocity;
}

// actually publising the message
void PurePursuit::publish_message(double steering_angle) {
  if (num_waypoints <= 0) {
    return;
  }

  auto drive_msgObj = ackermann_msgs::msg::AckermannDriveStamped();
  if (steering_angle < 0.0) {
    drive_msgObj.drive.steering_angle =
        std::max(steering_angle, -to_radians(steering_limit));
  } else {
    drive_msgObj.drive.steering_angle =
        std::min(steering_angle, to_radians(steering_limit));
  }

  curr_velocity = get_velocity(drive_msgObj.drive.steering_angle);
  drive_msgObj.drive.speed = curr_velocity;

  RCLCPP_INFO(this->get_logger(),
              "index: %d ... distance: %.2fm ... Speed: %.2fm/s ... Steering "
              "Angle: %.2f ... K_p: %.2f ... velocity_percentage: %.2f",
              waypoints.index,
              p2pdist(waypoints.X[waypoints.index], x_car_world,
                      waypoints.Y[waypoints.index], y_car_world),
              drive_msgObj.drive.speed,
              to_degrees(drive_msgObj.drive.steering_angle), K_p,
              velocity_percentage);

  publisher_drive->publish(drive_msgObj);
}

// odom callback
// @param: odom message
// getting hte waypoitn for that location and then basicalyl gettitn ghte
// steering_angle and then  publishing the hting
void PurePursuit::odom_callback(
    const nav_msgs::msg::Odometry::ConstSharedPtr odom_submsgObj) {
  x_car_world = odom_submsgObj->pose.pose.position.x;
  y_car_world = odom_submsgObj->pose.pose.position.y;

  get_waypoint();
  transformandinterp_waypoint();
  double steering_angle = p_controller();
  publish_message(steering_angle);
}

// timer_backk back
// basically periodically reading the live tuning paramter from the purePursuit
// node and then copies them in a cpp member basically for finetuning wihtout
// having to recomple or restart the code
void PurePursuit::timer_callback() {
  K_p = this->get_parameter("K_p").as_double();
  velocity_percentage = this->get_parameter("velocity_percentage").as_double();
  min_lookahead = this->get_parameter("min_lookahead").as_double();
  max_lookahead = this->get_parameter("max_lookahead").as_double();
  lookahead_ratio = this->get_parameter("lookahead_ratio").as_double();
  steering_limit = this->get_parameter("steering_limit").as_double();
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node_ptr = std::make_shared<PurePursuit>();
  rclcpp::spin(node_ptr);
  rclcpp::shutdown();
  return 0;
}
