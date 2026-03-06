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

#include "rviz_aerial_plugins/displays/flight_info/vehicle_information_widget.hpp"
#include <filesystem>
#include <batman/packet.h>

// Helper to get path inside the 'values' directory and ensure it exists
static inline std::string valuesPath(const std::string &filename)
{
  namespace fs = std::filesystem;
  fs::path dir("values");
  std::error_code ec;
  fs::create_directories(dir, ec); // ignore error if already exists
  return (dir / filename).string();
}

#include <std_srvs/srv/trigger.hpp>

VehicleInformationWidget::VehicleInformationWidget(QWidget *parent)
{
  Q_UNUSED(parent);
  // Make the node name unique per widget instance to avoid collisions
  std::string node_name = std::string("vehicle_information_widget_node_") + std::to_string(reinterpret_cast<uintptr_t>(this));
  node_ = std::make_shared<rclcpp::Node>(node_name);

  // Initialize the Roll PID publisher (renamed to be explicit)
  pid_publisher_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("roll_pid_values", 10);

  roll_angle_publisher_ = node_->create_publisher<std_msgs::msg::Float32>("set_roll_angle", 10);

  // Depth, Pitch, and Yaw publishers
  depth_pid_publisher_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("depth_pid_values", 10);
  pitch_pid_publisher_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("pitch_pid_values", 10);
  yaw_pid_publisher_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>("yaw_pid_values", 10);
  depth_setpoint_publisher_ = node_->create_publisher<std_msgs::msg::Float32>("set_depth", 10);
  pitch_setpoint_publisher_ = node_->create_publisher<std_msgs::msg::Float32>("set_pitch", 10);
  yaw_setpoint_publisher_ = node_->create_publisher<std_msgs::msg::Float32>("set_yaw", 10);

  // Widget no longer subscribes to /joy/buttons_mask; the containing
  // FlighInfoDisplay now owns that subscription and calls the
  // setRollStatus / setDepthStatus helpers on this widget. This avoids
  // duplicated control paths and keeps the widget focused on UI/publishers.

  QFont font;
  font.setBold(true);
  font.setPointSize(8); // Smaller font for compactness

  // Create labels with shorter names
  alt_text = new QLabel("Depth:");
  alt_label = new QLabel("-0.1");
  ground_speed_text = new QLabel("Temp:");
  ground_speed_label = new QLabel("0.0");
  ping_text = new QLabel("Alt:");
  ping_label = new QLabel("0.00");
  ping2_text = new QLabel("Fwd:");
  ping2_label = new QLabel("0.00");
  roll_text = new QLabel("Roll Ctrl:");
  roll_label = new QLabel("Inactive");
  current_roll_text = new QLabel("Roll:");
  current_roll_label = new QLabel("0.0°");

  pitch_text = new QLabel("Pitch:");
  pitch_label = new QLabel("0.0°"); // Set smaller font and alignment for all labels
  QList<QLabel *> labels = {alt_text, alt_label, ground_speed_text, ground_speed_label,
                            ping_text, ping_label, ping2_text, ping2_label,
                            roll_text, roll_label, current_roll_text, current_roll_label,
                            pitch_text, pitch_label};
  for (QLabel *label : labels)
  {
    label->setFont(font);
    label->setAlignment(Qt::AlignLeft);
  }

  // Create a compact grid layout - 2 columns x multiple rows
  QGridLayout *grid = new QGridLayout;
  grid->setSpacing(2);                  // Minimal spacing
  grid->setContentsMargins(2, 2, 2, 2); // Minimal margins

  grid->addWidget(alt_text, 0, 0);
  grid->addWidget(alt_label, 0, 1);
  grid->addWidget(ground_speed_text, 0, 2);
  grid->addWidget(ground_speed_label, 0, 3);

  // Row 1: Altitude and Forward Sonar
  grid->addWidget(ping_text, 1, 0);
  grid->addWidget(ping_label, 1, 1);
  grid->addWidget(ping2_text, 1, 2);
  grid->addWidget(ping2_label, 1, 3);

  // Row 2: Current Roll and Pitch (removed roll status from here)
  grid->addWidget(current_roll_text, 2, 0);
  grid->addWidget(current_roll_label, 2, 1);
  grid->addWidget(pitch_text, 2, 2);
  grid->addWidget(pitch_label, 2, 3);

  // Row 4: PID Controls - spanning full width
  QLabel *p_text = new QLabel("P:");
  p_input = new QLineEdit("0.1");
  QLabel *i_text = new QLabel("I:");
  i_input = new QLineEdit("0.005");
  QLabel *d_text = new QLabel("D:");
  d_input = new QLineEdit("0.01");

  p_text->setFont(font);
  i_text->setFont(font);
  d_text->setFont(font);
  // Remove maximum width constraints to allow full expansion

  QHBoxLayout *pid_layout = new QHBoxLayout;
  pid_layout->setSpacing(5);
  pid_layout->addWidget(p_text);
  pid_layout->addWidget(p_input, 1); // stretch factor 1
  pid_layout->addWidget(i_text);
  pid_layout->addWidget(i_input, 1); // stretch factor 1
  pid_layout->addWidget(d_text);
  pid_layout->addWidget(d_input, 1); // stretch factor 1

  // Depth PID controls
  QLabel *depth_p_text = new QLabel("Depth P:");
  depth_p_input = new QLineEdit("0.2");
  QLabel *depth_i_text = new QLabel("I:");
  depth_i_input = new QLineEdit("0.01");
  QLabel *depth_d_text = new QLabel("D:");
  depth_d_input = new QLineEdit("0.02");

  depth_p_text->setFont(font);
  depth_i_text->setFont(font);
  depth_d_text->setFont(font);

  QHBoxLayout *depth_pid_layout = new QHBoxLayout;
  depth_pid_layout->setSpacing(5);
  depth_pid_layout->addWidget(depth_p_text);
  depth_pid_layout->addWidget(depth_p_input, 1);
  depth_pid_layout->addWidget(depth_i_text);
  depth_pid_layout->addWidget(depth_i_input, 1);
  depth_pid_layout->addWidget(depth_d_text);
  depth_pid_layout->addWidget(depth_d_input, 1);

  // Desired depth input and button
  QLabel *desired_depth_text = new QLabel("Desired Depth:");
  desired_depth_input = new QLineEdit("-0.1");
  desired_depth_text->setFont(font);
  set_depth_button = new QPushButton("Set Depth");
  set_depth_button->setMaximumHeight(25);

  // Emergency surface button: publish depth=0 (surface)
  emergency_surface_button = new QPushButton("EMERGENCY SURFACE");
  emergency_surface_button->setMaximumHeight(25);
  emergency_surface_button->setStyleSheet("background-color: #d9534f; color: white; font-weight: bold;");

  // Zero depth button: call zero_depth service
  zero_depth_button = new QPushButton("Zero Depth");
  zero_depth_button->setMaximumHeight(25);

  // AI enable toggle button (checkable). When checked -> enabled.
  ai_enable_button = new QPushButton("AI Depth Control");
  ai_enable_button->setCheckable(true);
  ai_enable_button->setChecked(false); // disabled by default
  ai_enable_button->setMaximumHeight(25);
  // Light styling; grey when active (checked)
  ai_enable_button->setStyleSheet("QPushButton:checked { background-color: #888888; color: white; font-weight: bold; } QPushButton { background-color: none; }");

  // Create publisher for AI enable topic
  ai_enable_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("ai_depth_enable", 10);
  // Publish initial disabled state so subscribers know AI depth control is off
  publishAIDepthEnable(false);

  // Create client for zero depth service
  zero_depth_client_ = node_->create_client<std_srvs::srv::Trigger>("zero_depth");

  // Publishers for controller active status so these can be recorded
  roll_status_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("roll_pid_active", 10);
  depth_status_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("depth_pid_active", 10);
  // Publisher for pitch controller active status
  pitch_status_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("pitch_pid_active", 10);
  yaw_status_publisher_ = node_->create_publisher<std_msgs::msg::Bool>("yaw_pid_active", 10);

  // Subscribe to compact button mask so the UI reflects hardware toggles
  buttons_mask_sub_ = node_->create_subscription<std_msgs::msg::UInt16>(
      "joy/buttons_mask", 10,
      [this](std_msgs::msg::UInt16::SharedPtr m)
      {
        uint16_t mask = static_cast<uint16_t>(m->data & 0xFFFF);

        // Roll: enable bit 0, disable bit 1
        bool roll_active = (mask & Batman::BUTTON_ROLL_ENABLE);
        if (mask & Batman::BUTTON_ROLL_DISABLE)
          roll_active = false;
        setRollStatus(roll_active);

        // Depth: enable bit 3, disable bit 4
        bool depth_active = (mask & Batman::BUTTON_DEPTH_ENABLE);
        if (mask & Batman::BUTTON_DEPTH_DISABLE)
          depth_active = false;
        setDepthStatus(depth_active);

        // Pitch: enable bit 6, disable bit 7
        bool pitch_active = (mask & Batman::BUTTON_PITCH_ENABLE);
        if (mask & Batman::BUTTON_PITCH_DISABLE)
          pitch_active = false;
        setPitchStatus(pitch_active);

        // Yaw: enable bit 15, disable bit 11
        bool yaw_active = (mask & Batman::BUTTON_YAW_ENABLE);
        if (mask & Batman::BUTTON_YAW_DISABLE)
          yaw_active = false;
        setYawStatus(yaw_active);
      });

  // Publish initial states (defaults false)
  {
    std_msgs::msg::Bool msg;
    msg.data = roll_active_;
    roll_status_publisher_->publish(msg);
  }
  {
    std_msgs::msg::Bool msg;
    msg.data = depth_active_;
    depth_status_publisher_->publish(msg);
  }
  {
    std_msgs::msg::Bool msg;
    msg.data = pitch_active_;
    pitch_status_publisher_->publish(msg);
  }
  {
    std_msgs::msg::Bool msg;
    msg.data = yaw_active_;
    yaw_status_publisher_->publish(msg);
  }

  QHBoxLayout *desired_depth_layout = new QHBoxLayout;
  desired_depth_layout->setSpacing(5);
  // Make the desired depth input expand so the user can see the full value while typing
  desired_depth_input->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  desired_depth_input->setMinimumWidth(120);
  desired_depth_layout->addWidget(desired_depth_text);
  // give the input a larger stretch so it takes most of the horizontal space
  desired_depth_layout->addWidget(desired_depth_input, 2);
  // Place the Publish Depth PID button next to the desired input to save space
  publish_depth_pid_button = new QPushButton("Publish");
  publish_depth_pid_button->setMaximumHeight(25);
  desired_depth_layout->addWidget(publish_depth_pid_button);
  desired_depth_layout->addWidget(set_depth_button);
  desired_depth_layout->addWidget(emergency_surface_button);
  desired_depth_layout->addWidget(zero_depth_button);
  // Allow the AI enable button to expand to fill the remaining space to the right
  ai_enable_button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  desired_depth_layout->addWidget(ai_enable_button);
  // Add a final stretch to absorb any extra space (keeps layout stable)
  desired_depth_layout->addStretch(1);

  // Depth controller status indicator (styled like roll status)
  depth_ctrl_text = new QLabel("Depth Ctrl:");
  depth_ctrl_label = new QLabel("Inactive");
  depth_ctrl_text->setFont(font);
  depth_ctrl_label->setFont(font);
  depth_ctrl_label->setAlignment(Qt::AlignLeft);

  // Roll controller status indicator
  roll_ctrl_text = new QLabel("Roll Ctrl:");
  roll_ctrl_label = new QLabel("Inactive");
  roll_ctrl_text->setFont(font);
  roll_ctrl_label->setFont(font);
  roll_ctrl_label->setAlignment(Qt::AlignLeft);

  // Pitch controller status indicator (placed next to depth status)
  pitch_ctrl_text = new QLabel("Pitch Ctrl:");
  pitch_ctrl_label = new QLabel("Inactive");
  pitch_ctrl_text->setFont(font);
  pitch_ctrl_label->setFont(font);
  pitch_ctrl_label->setAlignment(Qt::AlignLeft);

  // Yaw controller status indicator
  yaw_ctrl_text = new QLabel("Yaw Ctrl:");
  yaw_ctrl_label = new QLabel("Inactive");
  yaw_ctrl_text->setFont(font);
  yaw_ctrl_label->setFont(font);
  yaw_ctrl_label->setAlignment(Qt::AlignLeft);

  // Pitch PID controls
  QLabel *pitch_p_text = new QLabel("Pitch P:");
  pitch_p_input = new QLineEdit("0.05");
  QLabel *pitch_i_text = new QLabel("I:");
  pitch_i_input = new QLineEdit("0.001");
  QLabel *pitch_d_text = new QLabel("D:");
  pitch_d_input = new QLineEdit("0.005");

  pitch_p_text->setFont(font);
  pitch_i_text->setFont(font);
  pitch_d_text->setFont(font);

  QHBoxLayout *pitch_pid_layout = new QHBoxLayout;
  pitch_pid_layout->setSpacing(5);
  pitch_pid_layout->addWidget(pitch_p_text);
  pitch_pid_layout->addWidget(pitch_p_input, 1);
  pitch_pid_layout->addWidget(pitch_i_text);
  pitch_pid_layout->addWidget(pitch_i_input, 1);
  pitch_pid_layout->addWidget(pitch_d_text);
  pitch_pid_layout->addWidget(pitch_d_input, 1);

  // Desired pitch input and button
  QLabel *desired_pitch_text = new QLabel("Desired Pitch:");
  desired_pitch_input = new QLineEdit("0.0");
  desired_pitch_text->setFont(font);
  set_pitch_button = new QPushButton("Set Pitch");
  set_pitch_button->setMaximumHeight(25);

  QHBoxLayout *desired_pitch_layout = new QHBoxLayout;
  desired_pitch_layout->setSpacing(5);
  desired_pitch_layout->addWidget(desired_pitch_text);
  desired_pitch_layout->addWidget(desired_pitch_input, 1);
  // Place the Publish Pitch PID button next to the desired input
  publish_pitch_pid_button = new QPushButton("Publish");
  publish_pitch_pid_button->setMaximumHeight(25);
  desired_pitch_layout->addWidget(publish_pitch_pid_button);
  desired_pitch_layout->addWidget(set_pitch_button);

  // Yaw PID controls
  QLabel *yaw_p_text = new QLabel("Yaw P:");
  yaw_p_input = new QLineEdit("0.8");
  QLabel *yaw_i_text = new QLabel("I:");
  yaw_i_input = new QLineEdit("0.02");
  QLabel *yaw_d_text = new QLabel("D:");
  yaw_d_input = new QLineEdit("0.15");

  yaw_p_text->setFont(font);
  yaw_i_text->setFont(font);
  yaw_d_text->setFont(font);

  QHBoxLayout *yaw_pid_layout = new QHBoxLayout;
  yaw_pid_layout->setSpacing(5);
  yaw_pid_layout->addWidget(yaw_p_text);
  yaw_pid_layout->addWidget(yaw_p_input, 1);
  yaw_pid_layout->addWidget(yaw_i_text);
  yaw_pid_layout->addWidget(yaw_i_input, 1);
  yaw_pid_layout->addWidget(yaw_d_text);
  yaw_pid_layout->addWidget(yaw_d_input, 1);

  // Desired yaw input and button
  QLabel *desired_yaw_text = new QLabel("Desired Yaw:");
  desired_yaw_input = new QLineEdit("0.0");
  desired_yaw_text->setFont(font);
  set_yaw_button = new QPushButton("Set Yaw");
  set_yaw_button->setMaximumHeight(25);

  QHBoxLayout *desired_yaw_layout = new QHBoxLayout;
  desired_yaw_layout->setSpacing(5);
  desired_yaw_layout->addWidget(desired_yaw_text);
  desired_yaw_layout->addWidget(desired_yaw_input, 1);
  // Place the Publish Yaw PID button next to the desired input
  publish_yaw_pid_button = new QPushButton("Publish");
  publish_yaw_pid_button->setMaximumHeight(25);
  desired_yaw_layout->addWidget(publish_yaw_pid_button);
  desired_yaw_layout->addWidget(set_yaw_button);

  // Row 4: Roll Angle Input - spanning full width
  QLabel *roll_angle_text = new QLabel("Desired Roll:");
  roll_angle_input = new QLineEdit("0.0");
  roll_angle_text->setFont(font);
  // Remove maximum width constraint

  QHBoxLayout *roll_angle_layout = new QHBoxLayout;
  roll_angle_layout->setSpacing(5);
  roll_angle_layout->addWidget(roll_angle_text);
  roll_angle_layout->addWidget(roll_angle_input, 1); // stretch factor 1 to span remaining width

  // Row 5: Buttons - spanning full width
  publish_pid_button = new QPushButton("Publish");
  set_roll_angle_button = new QPushButton("Set Roll");
  publish_pid_button->setMaximumHeight(25);
  set_roll_angle_button->setMaximumHeight(25);

  connect(publish_pid_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishPIDValues);
  connect(set_roll_angle_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishRollAngle);

  connect(publish_depth_pid_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishDepthPIDValues);
  connect(set_depth_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishDesiredDepth);
  connect(emergency_surface_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishEmergencySurface);
  connect(zero_depth_button, &QPushButton::clicked, this, &VehicleInformationWidget::zeroDepth);
  connect(ai_enable_button, &QPushButton::toggled, this, &VehicleInformationWidget::publishAIDepthEnable);
  connect(publish_pitch_pid_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishPitchPIDValues);
  connect(set_pitch_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishDesiredPitch);
  connect(publish_yaw_pid_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishYawPIDValues);
  connect(set_yaw_button, &QPushButton::clicked, this, &VehicleInformationWidget::publishDesiredYaw);
  connect(zero_depth_button, &QPushButton::clicked, this, &VehicleInformationWidget::zeroDepth);

  QHBoxLayout *button_layout = new QHBoxLayout;
  button_layout->setSpacing(5);
  // The Publish PID button will be placed next to the Roll Angle input to save space
  // (so we don't add it to this bottom button bar)

  // Place the Set Roll button next to the roll angle input (like depth/pitch)
  // Add Publish PID button next to roll input, then the Set Roll button
  roll_angle_layout->addWidget(publish_pid_button);
  roll_angle_layout->addWidget(set_roll_angle_button);

  // Main layout
  QVBoxLayout *main_layout = new QVBoxLayout;
  main_layout->setSpacing(2);
  main_layout->setContentsMargins(2, 2, 2, 2);
  main_layout->addLayout(grid);
  main_layout->addLayout(depth_pid_layout);
  main_layout->addLayout(desired_depth_layout);
  // add depth controller status right after depth pid controls
  QHBoxLayout *depth_status_layout = new QHBoxLayout;
  depth_status_layout->setSpacing(5);
  depth_status_layout->addWidget(roll_ctrl_text);
  depth_status_layout->addWidget(roll_ctrl_label);
  depth_status_layout->addWidget(depth_ctrl_text);
  depth_status_layout->addWidget(depth_ctrl_label);
  depth_status_layout->addWidget(pitch_ctrl_text);
  depth_status_layout->addWidget(pitch_ctrl_label);
  depth_status_layout->addWidget(yaw_ctrl_text);
  depth_status_layout->addWidget(yaw_ctrl_label);
  main_layout->addLayout(depth_status_layout);
  main_layout->addLayout(pitch_pid_layout);
  main_layout->addLayout(desired_pitch_layout);
  main_layout->addLayout(yaw_pid_layout);
  main_layout->addLayout(desired_yaw_layout);
  main_layout->addLayout(pid_layout);
  main_layout->addLayout(roll_angle_layout);
  // Place roll controller gains near the bottom (after roll angle input)

  // bottom button bar removed to reduce vertical clutter (publish buttons are next to inputs)

  setLayout(main_layout);

  // Load the latest saved PID values when the widget initializes
  loadLatestPIDValues();
  // Publish the latest saved PID gains and desired setpoints so they are active on the network
  publishLatestRollValues();
  publishLatestDepthValues();
  publishLatestPitchValues();
  publishLatestYawValues();
}

void VehicleInformationWidget::setFlightTime()
{
}

void VehicleInformationWidget::setGroundSpeed(float speed)
{
  ground_speed_label->setText(QString("%1").arg(speed));
}

void VehicleInformationWidget::setAlt(float alt)
{
  alt_label->setText(QString("%1").arg(alt));
}

void VehicleInformationWidget::setPingInfo(float distance, float confidence)
{
  Q_UNUSED(confidence);
  // distance is provided in mm; convert to meters and show only the numeric value
  float distance_m = distance / 1000.0f;
  QString text = QString("%1 m").arg(distance_m, 0, 'f', 2);
  ping_label->setText(text);
}

void VehicleInformationWidget::setPing2Info(float distance2, float confidence2)
{
  Q_UNUSED(confidence2);
  // distance2 is provided in mm; convert to meters and show only the numeric value
  float distance2_m = distance2 / 1000.0f;
  QString text = QString("%1 m").arg(distance2_m, 0, 'f', 2);
  ping2_label->setText(text);
}

// Function to set roll controller status
void VehicleInformationWidget::setRollStatus(bool active)
{
  if (roll_active_ == active)
  {
    // No state change: avoid re-publishing and redundant UI updates
    return;
  }
  QString status = active ? "Active" : "Inactive";
  QString color = active ? "green" : "red";

  roll_active_ = active;
  // Update UI
  roll_ctrl_label->setText(active ? "Active" : "Inactive");
  if (active)
  {
    roll_ctrl_label->setStyleSheet("color: green; font-weight: bold;");
  }
  else
  {
    roll_ctrl_label->setStyleSheet("color: red; font-weight: normal;");
  }

  // Use HTML formatting to color the text
  QString styled_text = QString("<span style='color:%1'>%2</span>")
                            .arg(color, status);

  roll_ctrl_label->setText(styled_text);
  // Publish status update so it can be recorded
  if (roll_status_publisher_)
  {
    std_msgs::msg::Bool st;
    st.data = active;
    roll_status_publisher_->publish(st);
  }
}

void VehicleInformationWidget::setDepthStatus(bool active)
{
  if (depth_active_ == active)
  {
    // No state change: avoid re-publishing and redundant UI updates
    return;
  }
  QString status = active ? "Active" : "Inactive";
  QString color = active ? "green" : "red";

  depth_active_ = active;
  // Update UI
  depth_ctrl_label->setText(active ? "Active" : "Inactive");
  if (active)
  {
    depth_ctrl_label->setStyleSheet("color: green; font-weight: bold;");
  }
  else
  {
    depth_ctrl_label->setStyleSheet("color: red; font-weight: normal;");
  }

  // Use HTML formatting to color the text
  QString styled_text = QString("<span style='color:%1'>%2</span>").arg(color, status);
  depth_ctrl_label->setText(styled_text);

  // Publish status update so it can be recorded
  if (depth_status_publisher_)
  {
    std_msgs::msg::Bool st;
    st.data = active;
    depth_status_publisher_->publish(st);
  }
}

// Function to set pitch controller status
void VehicleInformationWidget::setPitchStatus(bool active)
{
  if (pitch_active_ == active)
  {
    // No state change: avoid re-publishing and redundant UI updates
    return;
  }
  QString status = active ? "Active" : "Inactive";
  QString color = active ? "green" : "red";

  pitch_active_ = active;
  // Update UI
  pitch_ctrl_label->setText(active ? "Active" : "Inactive");
  if (active)
  {
    pitch_ctrl_label->setStyleSheet("color: green; font-weight: bold;");
  }
  else
  {
    pitch_ctrl_label->setStyleSheet("color: red; font-weight: normal;");
  }

  // Use HTML formatting to color the text
  QString styled_text = QString("<span style='color:%1'>%2</span>").arg(color, status);
  pitch_ctrl_label->setText(styled_text);

  // Publish status update so it can be recorded
  if (pitch_status_publisher_)
  {
    std_msgs::msg::Bool st;
    st.data = active;
    pitch_status_publisher_->publish(st);
  }
}

// Function to set yaw controller status
void VehicleInformationWidget::setYawStatus(bool active)
{
  if (yaw_active_ == active)
  {
    // No state change: avoid re-publishing and redundant UI updates
    return;
  }
  QString status = active ? "Active" : "Inactive";
  QString color = active ? "green" : "red";

  yaw_active_ = active;
  // Update UI
  yaw_ctrl_label->setText(active ? "Active" : "Inactive");
  if (active)
  {
    yaw_ctrl_label->setStyleSheet("color: green; font-weight: bold;");
  }
  else
  {
    yaw_ctrl_label->setStyleSheet("color: red; font-weight: normal;");
  }

  // Use HTML formatting to color the text
  QString styled_text = QString("<span style='color:%1'>%2</span>").arg(color, status);
  yaw_ctrl_label->setText(styled_text);

  // Publish status update so it can be recorded
  if (yaw_status_publisher_)
  {
    std_msgs::msg::Bool st;
    st.data = active;
    yaw_status_publisher_->publish(st);
  }
}

void VehicleInformationWidget::publishPIDValues()
{
  // Retrieve current PID values from input fields
  float p = p_input->text().toFloat();
  float i = i_input->text().toFloat();
  float d = d_input->text().toFloat();

  // Prepare the message to publish
  std_msgs::msg::Float32MultiArray pid_msg;
  pid_msg.data = {p, i, d};

  // Publish the message
  pid_publisher_->publish(pid_msg);

  // Save PID values to file with timestamp for record keeping
  savePIDValuesToFile(p, i, d);

  // Debugging message (optional)
  RCLCPP_INFO(node_->get_logger(), "Published PID values - P: %f, I: %f, D: %f", p, i, d);
}

void VehicleInformationWidget::publishRollAngle()
{
  // Retrieve the roll angle value from input field
  float roll_angle = roll_angle_input->text().toFloat();

  // Prepare the message to publish
  std_msgs::msg::Float32 roll_msg;
  roll_msg.data = roll_angle;

  // Publish the message
  roll_angle_publisher_->publish(roll_msg);

  // Save desired roll angle to file so it can be restored on next start
  saveDesiredRollToFile(roll_angle);

  // Debugging message (optional)
  RCLCPP_INFO(node_->get_logger(), "Published Roll Angle - Roll: %f", roll_angle);
}

void VehicleInformationWidget::setCurrentRoll(float roll)
{
  if (current_roll_label)
  {
    current_roll_label->setText(QString("%1°").arg(roll, 0, 'f', 1));
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "current_roll_label is null");
  }
}

void VehicleInformationWidget::setPitch(float pitch)
{
  if (pitch_label)
  {
    pitch_label->setText(QString("%1°").arg(pitch, 0, 'f', 1));
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "pitch_label is null");
  }
}

void VehicleInformationWidget::savePIDValuesToFile(float p, float i, float d)
{
  // Get current timestamp
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  // Open file in append mode to keep record of all experiments
  std::ofstream file(valuesPath("pid_values_roll_history.txt"), std::ios::app);
  if (file.is_open())
  {
    // Write timestamp and PID values
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - P: " << p << ", I: " << i << ", D: " << d << std::endl;
    file.close();

    // Also update the "latest" file for quick access
    std::ofstream latest_file(valuesPath("pid_values_roll_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << p << " " << i << " " << d << std::endl;
      latest_file.close();
    }

    RCLCPP_INFO(node_->get_logger(), "Saved PID values to file - P: %f, I: %f, D: %f", p, i, d);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing PID values");
  }
}

void VehicleInformationWidget::loadLatestPIDValues()
{
  // First try to load from the latest values file (roll controller)
  std::ifstream latest_file(valuesPath("pid_values_roll_latest.txt"));
  if (latest_file.is_open())
  {
    float p, i, d;
    if (latest_file >> p >> i >> d)
    {
      // Set the input fields with loaded values
      p_input->setText(QString::number(p, 'f', 3));
      i_input->setText(QString::number(i, 'f', 5));
      d_input->setText(QString::number(d, 'f', 3));

      RCLCPP_INFO(node_->get_logger(), "Loaded latest PID values - P: %f, I: %f, D: %f", p, i, d);
      latest_file.close();
      // Do NOT return here: still need to attempt loading depth and pitch PID values below.
    }
    latest_file.close();
  }

  // Fallback: try to load from history file (last entry) for roll controller
  std::ifstream history_file(valuesPath("pid_values_roll_history.txt"));
  if (history_file.is_open())
  {
    std::string line;
    std::string last_line;

    // Read all lines and keep the last one
    while (std::getline(history_file, line))
    {
      if (!line.empty())
      {
        last_line = line;
      }
    }
    history_file.close();

    if (!last_line.empty())
    {
      // Parse the last line using regex to extract P, I, D values
      std::regex pid_regex(R"(P:\s*([\d.-]+),\s*I:\s*([\d.-]+),\s*D:\s*([\d.-]+))");
      std::smatch matches;

      if (std::regex_search(last_line, matches, pid_regex) && matches.size() == 4)
      {
        float p = std::stof(matches[1].str());
        float i = std::stof(matches[2].str());
        float d = std::stof(matches[3].str());

        // Set the input fields with loaded values
        p_input->setText(QString::number(p, 'f', 3));
        i_input->setText(QString::number(i, 'f', 5));
        d_input->setText(QString::number(d, 'f', 3));

        RCLCPP_INFO(node_->get_logger(), "Loaded latest PID values from history - P: %f, I: %f, D: %f", p, i, d);
        // Continue to load depth and pitch values below instead of returning early.
      }
    }
  }

  // If we reach here, either there was no roll latest/history file
  // or we have loaded roll values successfully. In all cases, attempt
  // to load depth and pitch PID values so they are populated too.
  // If no roll values were found above, we still fall through and use
  // the defaults set in the UI components.
  loadLatestDepthPIDValues();
  loadLatestPitchPIDValues();
  // Also load saved desired setpoints (roll, depth, pitch)
  loadLatestDesiredValues();
}

void VehicleInformationWidget::publishDepthPIDValues()
{
  float p = depth_p_input->text().toFloat();
  float i = depth_i_input->text().toFloat();
  float d = depth_d_input->text().toFloat();

  std_msgs::msg::Float32MultiArray pid_msg;
  pid_msg.data = {p, i, d};

  depth_pid_publisher_->publish(pid_msg);
  saveDepthPIDValuesToFile(p, i, d);
  RCLCPP_INFO(node_->get_logger(), "Published Depth PID values - P: %f, I: %f, D: %f", p, i, d);
}

void VehicleInformationWidget::publishPitchPIDValues()
{
  float p = pitch_p_input->text().toFloat();
  float i = pitch_i_input->text().toFloat();
  float d = pitch_d_input->text().toFloat();

  std_msgs::msg::Float32MultiArray pid_msg;
  pid_msg.data = {p, i, d};

  pitch_pid_publisher_->publish(pid_msg);
  savePitchPIDValuesToFile(p, i, d);
  RCLCPP_INFO(node_->get_logger(), "Published Pitch PID values - P: %f, I: %f, D: %f", p, i, d);
}

void VehicleInformationWidget::publishYawPIDValues()
{
  float p = yaw_p_input->text().toFloat();
  float i = yaw_i_input->text().toFloat();
  float d = yaw_d_input->text().toFloat();

  std_msgs::msg::Float32MultiArray pid_msg;
  pid_msg.data = {p, i, d};

  yaw_pid_publisher_->publish(pid_msg);
  saveYawPIDValuesToFile(p, i, d);
  RCLCPP_INFO(node_->get_logger(), "Published Yaw PID values - P: %f, I: %f, D: %f", p, i, d);
}

void VehicleInformationWidget::publishDesiredDepth()
{
  float depth = desired_depth_input->text().toFloat();
  std_msgs::msg::Float32 msg;
  msg.data = depth;
  depth_setpoint_publisher_->publish(msg);
  // Save desired depth so it is available on next start
  saveDesiredDepthToFile(depth);
  RCLCPP_INFO(node_->get_logger(), "Published Desired Depth - %f", depth);
}

void VehicleInformationWidget::publishEmergencySurface()
{
  // Emergency: command depth = 0 (surface)
  float surface_depth = 0.0f;
  std_msgs::msg::Float32 msg;
  msg.data = surface_depth;
  depth_setpoint_publisher_->publish(msg);

  // Update UI and save as desired depth
  if (desired_depth_input)
  {
    desired_depth_input->setText(QString::number(surface_depth, 'f', 3));
  }
  saveDesiredDepthToFile(surface_depth);

  RCLCPP_WARN(node_->get_logger(), "Emergency surface command published: depth=%f", surface_depth);
}

void VehicleInformationWidget::zeroDepth()
{
  if (!zero_depth_client_->wait_for_service(std::chrono::seconds(1)))
  {
    RCLCPP_ERROR(node_->get_logger(), "Zero depth service not available");
    return;
  }

  auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
  auto result_future = zero_depth_client_->async_send_request(request);

  // For simplicity, we don't wait for the result here, just send the request
  RCLCPP_INFO(node_->get_logger(), "Zero depth request sent");
}

void VehicleInformationWidget::publishAIDepthEnable(bool enabled)
{
  std_msgs::msg::Bool msg;
  msg.data = enabled;
  if (ai_enable_publisher_)
  {
    ai_enable_publisher_->publish(msg);
    RCLCPP_INFO(node_->get_logger(), "Published AI depth enable: %s", enabled ? "true" : "false");
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "AI enable publisher not initialized");
  }
}

void VehicleInformationWidget::publishDesiredPitch()
{
  float pitch = desired_pitch_input->text().toFloat();
  std_msgs::msg::Float32 msg;
  msg.data = pitch;
  pitch_setpoint_publisher_->publish(msg);
  // Save desired pitch so it is available on next start
  saveDesiredPitchToFile(pitch);
  RCLCPP_INFO(node_->get_logger(), "Published Desired Pitch - %f", pitch);
}

void VehicleInformationWidget::publishDesiredYaw()
{
  float yaw = desired_yaw_input->text().toFloat();
  std_msgs::msg::Float32 msg;
  msg.data = yaw;
  yaw_setpoint_publisher_->publish(msg);
  // Save desired yaw so it is available on next start
  saveDesiredYawToFile(yaw);
  RCLCPP_INFO(node_->get_logger(), "Published Desired Yaw - %f", yaw);
}

void VehicleInformationWidget::publishLatestDepthValues()
{
  // Load latest values from files into the UI, then publish them.
  loadLatestDepthPIDValues();
  loadLatestDesiredValues();
  // Publish the PID gains and desired setpoint using existing helpers
  publishDepthPIDValues();
  publishDesiredDepth();
  RCLCPP_INFO(node_->get_logger(), "Published latest depth PID and setpoint from files");
}

void VehicleInformationWidget::publishLatestPitchValues()
{
  // Load latest pitch PID gains and update the UI, but do NOT publish the
  // desired pitch setpoint automatically. Publishing desired pitch by
  // default can move the vehicle unexpectedly.
  loadLatestPitchPIDValues();
  loadLatestDesiredValues(); // populate UI with latest desired pitch but don't publish it
  publishPitchPIDValues();
  RCLCPP_INFO(node_->get_logger(), "Published latest pitch PID from files (desired pitch not published automatically)");
}

void VehicleInformationWidget::publishLatestYawValues()
{
  // Load latest yaw PID gains and update the UI, but do NOT publish the
  // desired yaw setpoint automatically. Publishing desired yaw by
  // default can move the vehicle unexpectedly.
  loadLatestYawPIDValues();
  loadLatestDesiredValues(); // populate UI with latest desired yaw but don't publish it
  publishYawPIDValues();
  RCLCPP_INFO(node_->get_logger(), "Published latest yaw PID from files (desired yaw not published automatically)");
}

void VehicleInformationWidget::publishLatestRollValues()
{
  // For roll, latest values include PID and roll angle
  loadLatestPIDValues(); // this also loads roll pid and desired setpoints
  publishPIDValues();
  publishRollAngle();
  RCLCPP_INFO(node_->get_logger(), "Published latest roll PID and roll angle from files");
}

void VehicleInformationWidget::saveDesiredRollToFile(float roll_angle)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("desired_roll_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - Roll: " << roll_angle << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("desired_roll_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << roll_angle << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved desired roll to file - %f", roll_angle);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing desired roll");
  }
}

void VehicleInformationWidget::saveDesiredDepthToFile(float depth)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("desired_depth_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - Depth: " << depth << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("desired_depth_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << depth << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved desired depth to file - %f", depth);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing desired depth");
  }
}

void VehicleInformationWidget::saveDesiredPitchToFile(float pitch)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("desired_pitch_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - Pitch: " << pitch << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("desired_pitch_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << pitch << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved desired pitch to file - %f", pitch);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing desired pitch");
  }
}

void VehicleInformationWidget::saveDesiredYawToFile(float yaw)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("desired_yaw_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - Yaw: " << yaw << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("desired_yaw_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << yaw << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved desired yaw to file - %f", yaw);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing desired yaw");
  }
}

void VehicleInformationWidget::loadLatestDesiredValues()
{
  // Desired roll
  std::ifstream latest_roll(valuesPath("desired_roll_latest.txt"));
  if (latest_roll.is_open())
  {
    float r;
    if (latest_roll >> r)
    {
      roll_angle_input->setText(QString::number(r, 'f', 2));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest desired roll - %f", r);
    }
    latest_roll.close();
  }

  // Desired depth
  std::ifstream latest_depth(valuesPath("desired_depth_latest.txt"));
  if (latest_depth.is_open())
  {
    float d;
    if (latest_depth >> d)
    {
      desired_depth_input->setText(QString::number(d, 'f', 3));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest desired depth - %f", d);
    }
    latest_depth.close();
  }

  // Desired pitch
  std::ifstream latest_pitch(valuesPath("desired_pitch_latest.txt"));
  if (latest_pitch.is_open())
  {
    float p;
    if (latest_pitch >> p)
    {
      desired_pitch_input->setText(QString::number(p, 'f', 2));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest desired pitch - %f", p);
    }
    latest_pitch.close();
  }

  // Desired yaw
  std::ifstream latest_yaw(valuesPath("desired_yaw_latest.txt"));
  if (latest_yaw.is_open())
  {
    float y;
    if (latest_yaw >> y)
    {
      desired_yaw_input->setText(QString::number(y, 'f', 2));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest desired yaw - %f", y);
    }
    latest_yaw.close();
  }
}

void VehicleInformationWidget::saveDepthPIDValuesToFile(float p, float i, float d)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("pid_values_depth_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - P: " << p << ", I: " << i << ", D: " << d << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("pid_values_depth_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << p << " " << i << " " << d << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved Depth PID values to file - P: %f, I: %f, D: %f", p, i, d);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing Depth PID values");
  }
}

void VehicleInformationWidget::savePitchPIDValuesToFile(float p, float i, float d)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("pid_values_pitch_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - P: " << p << ", I: " << i << ", D: " << d << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("pid_values_pitch_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << p << " " << i << " " << d << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved Pitch PID values to file - P: %f, I: %f, D: %f", p, i, d);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing Pitch PID values");
  }
}

void VehicleInformationWidget::saveYawPIDValuesToFile(float p, float i, float d)
{
  auto now = std::chrono::system_clock::now();
  auto time_t = std::chrono::system_clock::to_time_t(now);

  std::ofstream file(valuesPath("pid_values_yaw_history.txt"), std::ios::app);
  if (file.is_open())
  {
    file << std::put_time(std::localtime(&time_t), "%Y-%m-%d %H:%M:%S")
         << " - P: " << p << ", I: " << i << ", D: " << d << std::endl;
    file.close();

    std::ofstream latest_file(valuesPath("pid_values_yaw_latest.txt"));
    if (latest_file.is_open())
    {
      latest_file << p << " " << i << " " << d << std::endl;
      latest_file.close();
    }
    RCLCPP_INFO(node_->get_logger(), "Saved Yaw PID values to file - P: %f, I: %f, D: %f", p, i, d);
  }
  else
  {
    RCLCPP_ERROR(node_->get_logger(), "Failed to open file for writing Yaw PID values");
  }
}

void VehicleInformationWidget::loadLatestDepthPIDValues()
{
  std::ifstream latest_file(valuesPath("pid_values_depth_latest.txt"));
  if (latest_file.is_open())
  {
    float p, i, d;
    if (latest_file >> p >> i >> d)
    {
      depth_p_input->setText(QString::number(p, 'f', 3));
      depth_i_input->setText(QString::number(i, 'f', 5));
      depth_d_input->setText(QString::number(d, 'f', 3));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest Depth PID values - P: %f, I: %f, D: %f", p, i, d);
      latest_file.close();
      return;
    }
    latest_file.close();
  }

  std::ifstream history_file(valuesPath("pid_values_depth_history.txt"));
  if (history_file.is_open())
  {
    std::string line;
    std::string last_line;
    while (std::getline(history_file, line))
    {
      if (!line.empty())
      {
        last_line = line;
      }
    }
    history_file.close();

    if (!last_line.empty())
    {
      std::regex pid_regex(R"(P:\s*([\d.-]+),\s*I:\s*([\d.-]+),\s*D:\s*([\d.-]+))");
      std::smatch matches;
      if (std::regex_search(last_line, matches, pid_regex) && matches.size() == 4)
      {
        float p = std::stof(matches[1].str());
        float i = std::stof(matches[2].str());
        float d = std::stof(matches[3].str());
        depth_p_input->setText(QString::number(p, 'f', 3));
        depth_i_input->setText(QString::number(i, 'f', 5));
        depth_d_input->setText(QString::number(d, 'f', 3));
        RCLCPP_INFO(node_->get_logger(), "Loaded Depth PID values from history - P: %f, I: %f, D: %f", p, i, d);
        return;
      }
    }
  }
}

void VehicleInformationWidget::loadLatestPitchPIDValues()
{
  std::ifstream latest_file(valuesPath("pid_values_pitch_latest.txt"));
  if (latest_file.is_open())
  {
    float p, i, d;
    if (latest_file >> p >> i >> d)
    {
      pitch_p_input->setText(QString::number(p, 'f', 3));
      pitch_i_input->setText(QString::number(i, 'f', 5));
      pitch_d_input->setText(QString::number(d, 'f', 3));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest Pitch PID values - P: %f, I: %f, D: %f", p, i, d);
      latest_file.close();
      return;
    }
    latest_file.close();
  }

  std::ifstream history_file(valuesPath("pid_values_pitch_history.txt"));
  if (history_file.is_open())
  {
    std::string line;
    std::string last_line;
    while (std::getline(history_file, line))
    {
      if (!line.empty())
      {
        last_line = line;
      }
    }
    history_file.close();

    if (!last_line.empty())
    {
      std::regex pid_regex(R"(P:\s*([\d.-]+),\s*I:\s*([\d.-]+),\s*D:\s*([\d.-]+))");
      std::smatch matches;
      if (std::regex_search(last_line, matches, pid_regex) && matches.size() == 4)
      {
        float p = std::stof(matches[1].str());
        float i = std::stof(matches[2].str());
        float d = std::stof(matches[3].str());
        pitch_p_input->setText(QString::number(p, 'f', 3));
        pitch_i_input->setText(QString::number(i, 'f', 5));
        pitch_d_input->setText(QString::number(d, 'f', 3));
        RCLCPP_INFO(node_->get_logger(), "Loaded Pitch PID values from history - P: %f, I: %f, D: %f", p, i, d);
        return;
      }
    }
  }
}

void VehicleInformationWidget::loadLatestYawPIDValues()
{
  std::ifstream latest_file(valuesPath("pid_values_yaw_latest.txt"));
  if (latest_file.is_open())
  {
    float p, i, d;
    if (latest_file >> p >> i >> d)
    {
      yaw_p_input->setText(QString::number(p, 'f', 3));
      yaw_i_input->setText(QString::number(i, 'f', 5));
      yaw_d_input->setText(QString::number(d, 'f', 3));
      RCLCPP_INFO(node_->get_logger(), "Loaded latest Yaw PID values - P: %f, I: %f, D: %f", p, i, d);
      latest_file.close();
      return;
    }
    latest_file.close();
  }

  std::ifstream history_file(valuesPath("pid_values_yaw_history.txt"));
  if (history_file.is_open())
  {
    std::string line;
    std::string last_line;
    while (std::getline(history_file, line))
    {
      if (!line.empty())
      {
        last_line = line;
      }
    }
    history_file.close();

    if (!last_line.empty())
    {
      std::regex pid_regex(R"(P:\s*([\d.-]+),\s*I:\s*([\d.-]+),\s*D:\s*([\d.-]+))");
      std::smatch matches;
      if (std::regex_search(last_line, matches, pid_regex) && matches.size() == 4)
      {
        float p = std::stof(matches[1].str());
        float i = std::stof(matches[2].str());
        float d = std::stof(matches[3].str());
        yaw_p_input->setText(QString::number(p, 'f', 3));
        yaw_i_input->setText(QString::number(i, 'f', 5));
        yaw_d_input->setText(QString::number(d, 'f', 3));
        RCLCPP_INFO(node_->get_logger(), "Loaded Yaw PID values from history - P: %f, I: %f, D: %f", p, i, d);
        return;
      }
    }
  }
}