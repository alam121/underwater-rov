// Copyright 2019 Open Source Robotics Foundation, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef VEHICLE_INFORMATION_WIDGET_H
#define VEHICLE_INFORMATION_WIDGET_H

#include <QWidget>
#include <QLabel>
#include <QHBoxLayout>
#include <QGroupBox>
#include <QPushButton>
#include <QLineEdit> // Include QLineEdit for editable PID values
#include <std_msgs/msg/float32_multi_array.hpp>
#include <fstream>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <regex>
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int16.hpp"

#include <std_srvs/srv/trigger.hpp>

#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"

class VehicleInformationWidget : public QWidget
{
public:
  VehicleInformationWidget(QWidget *parent = 0);

  void setAlt(float alt);
  void setGroundSpeed(float speed);
  void setPingInfo(float distance, float confidence);
  void setPing2Info(float distance2, float confidence2);
  void setFlightTime();
  void setRollStatus(bool active);
  void setDepthStatus(bool active);
  // Expose pitch status setter so parent panels can update it
  void setPitchStatus(bool active);
  void setYawStatus(bool active);
  void publishPIDValues(); // Slot for publishing PID values
  void publishRollAngle();
  void setCurrentRoll(float roll);
  void loadLatestPIDValues();                          // Load latest PID values from file
  void savePIDValuesToFile(float p, float i, float d); // Save PID values with timestamp
  void setLeakStatus(bool leak);
  void setPitch(float pitch);

private:
  QLabel *alt_text;
  QLabel *ground_speed_text;
  QLabel *alt_label;
  QLabel *ground_speed_label;

  QLabel *ping_text;
  QLabel *ping_label;

  QLabel *ping2_text;
  QLabel *ping2_label;

  QLabel *roll_text;
  QLabel *roll_label;

  // Depth controller status indicator
  QLabel *depth_ctrl_text;
  QLabel *depth_ctrl_label;
  // Roll controller status indicator
  QLabel *roll_ctrl_text;
  QLabel *roll_ctrl_label;
  // Pitch controller status indicator
  QLabel *pitch_ctrl_text;
  QLabel *pitch_ctrl_label;
  // Yaw controller status indicator
  QLabel *yaw_ctrl_text;
  QLabel *yaw_ctrl_label;

  QLabel *roll_angle_text;
  QLabel *roll_angle_label;

  QLabel *current_roll_text;
  QLabel *current_roll_label;

  QLabel *pitch_text;
  QLabel *pitch_label;

  // PID input fields
  QLineEdit *p_input;
  QLineEdit *i_input;
  QLineEdit *d_input;
  QLineEdit *roll_angle_input;

  // Depth PID input fields
  QLineEdit *depth_p_input;
  QLineEdit *depth_i_input;
  QLineEdit *depth_d_input;
  QLineEdit *desired_depth_input;

  // Pitch PID input fields
  QLineEdit *pitch_p_input;
  QLineEdit *pitch_i_input;
  QLineEdit *pitch_d_input;
  QLineEdit *desired_pitch_input;

  // Yaw PID input fields
  QLineEdit *yaw_p_input;
  QLineEdit *yaw_i_input;
  QLineEdit *yaw_d_input;
  QLineEdit *desired_yaw_input;

  // Publish button for PID values
  QPushButton *publish_pid_button;
  QPushButton *set_roll_angle_button;
  QPushButton *publish_depth_pid_button;
  QPushButton *publish_depth_latest_button;
  QPushButton *publish_pitch_pid_button;
  QPushButton *publish_pitch_latest_button;
  QPushButton *publish_yaw_pid_button;
  QPushButton *publish_yaw_latest_button;
  QPushButton *set_depth_button;
  QPushButton *set_pitch_button;
  QPushButton *set_yaw_button;
  QPushButton *emergency_surface_button;
  QPushButton *ai_enable_button;
  QPushButton *publish_roll_latest_button;
  QPushButton *zero_depth_button;

  // ROS 2 Node and Publisher for PID values
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pid_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr roll_angle_publisher_;
  // New publishers for depth, pitch, and yaw PID controllers and setpoints
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr depth_pid_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pitch_pid_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr yaw_pid_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr depth_setpoint_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pitch_setpoint_publisher_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr yaw_setpoint_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ai_enable_publisher_;

  // Publishers to expose whether controllers are active (so they can be recorded)
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr roll_status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr depth_status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pitch_status_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr yaw_status_publisher_;

  // Subscription to compact buttons mask (from joystick) so the widget can
  // update controller active/inactive indicators when hardware buttons are pressed.
  rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr buttons_mask_sub_;

  // Client for zero depth service
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr zero_depth_client_;

  bool roll_active_ = false;
  bool depth_active_ = false;
  bool pitch_active_ = false;
  bool yaw_active_ = false;

  // Controller status helpers

  // Publish functions for depth, pitch, and yaw
  void publishDepthPIDValues();
  void publishPitchPIDValues();
  void publishYawPIDValues();
  void publishDesiredDepth();
  void publishDesiredPitch();
  void publishDesiredYaw();

  // Emergency surface action: publish depth=0
  void publishEmergencySurface();

  // Zero depth action: call zero_depth service
  void zeroDepth();

  // Enable/disable AI-based depth control (published to /ai_depth_enable)
  void publishAIDepthEnable(bool enabled);

  // Publish latest saved values (PID + setpoint) for roll/depth/pitch/yaw
  void publishLatestDepthValues();
  void publishLatestPitchValues();
  void publishLatestYawValues();
  void publishLatestRollValues();

  // Save/load functions for desired setpoints (roll angle, depth, pitch, yaw)
  void saveDesiredRollToFile(float roll_angle);
  void saveDesiredDepthToFile(float depth);
  void saveDesiredPitchToFile(float pitch);
  void saveDesiredYawToFile(float yaw);
  void loadLatestDesiredValues();

  // Save/load functions for depth, pitch, and yaw PID values
  void saveDepthPIDValuesToFile(float p, float i, float d);
  void savePitchPIDValuesToFile(float p, float i, float d);
  void saveYawPIDValuesToFile(float p, float i, float d);
  void loadLatestDepthPIDValues();
  void loadLatestPitchPIDValues();
  void loadLatestYawPIDValues();
};

#endif // VEHICLE_INFORMATION_WIDGET_H
