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

#ifndef RVIZ_AERIAL_PLUGINS__PANELS__FLIGHTINFO__FLIGHTINFO_PANEL_HPP_
#define RVIZ_AERIAL_PLUGINS__PANELS__FLIGHTINFO__FLIGHTINFO_PANEL_HPP_

#include <memory>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>

#include <rviz_aerial_plugins/utils/utils.hpp>

#ifndef Q_MOC_RUN

#include "rviz_common/panel.hpp"
#include "rviz_common/display_context.hpp"
#include "rviz_aerial_plugins/visibility_control.hpp"
#include "proposed_aerial_msgs/msg/attitude.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rviz_aerial_plugins/displays/flight_info/compass_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/attitude_display_indicator_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/vehicle_information_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/dvl_widget.hpp"
#include "rviz_common/ros_integration/ros_node_abstraction_iface.hpp"
#include "rviz_common/properties/ros_topic_property.hpp"
#include "tf2/utils.h"
#include <batman_msgs/msg/out_packet.hpp>
#include <batman_msgs/msg/in_packet.hpp>
#include <batman_msgs/msg/pid_status.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include "std_msgs/msg/float32.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include "std_msgs/msg/u_int16.hpp"

#endif

namespace rviz_aerial_plugins
{

  namespace displays
  {

    class RVIZ_AERIAL_PLUGINS_PUBLIC FlighInfoDisplay : public rviz_common::Panel
    {
      Q_OBJECT
    public:
      FlighInfoDisplay(QWidget *parent = 0);
      ~FlighInfoDisplay() override;

      void onInitialize() override;

    private:
      rclcpp::Subscription<batman_msgs::msg::OutPacket>::SharedPtr vehicle_odometry_sub_;
      rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr vehicle_attitude_sub_;
      rclcpp::Subscription<batman_msgs::msg::OutPacket>::SharedPtr ping_distance_sub_;
      rclcpp::Subscription<batman_msgs::msg::OutPacket>::SharedPtr ping2_distance_sub_;
      rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr buttons_mask_sub_;
      rclcpp::Subscription<batman_msgs::msg::InPacket>::SharedPtr servos_input_sub_;
      rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr dvl_velocity_sub_;
      rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr dvl_altitude_sub_;
      rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr dvl_status_sub_;
      rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr dvl_dr_pose_sub_;
      rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr depth_sub_;
      rclcpp::Subscription<batman_msgs::msg::PIDStatus>::SharedPtr pid_status_sub_;
      uint16_t last_buttons_mask_ = 0;
      void subscribe2topics();

      QLabel *roll_label_;

    private slots:

    protected:
      CompassWidget *compass_widget_;
      ADIWidget *adi_widget_;
      VehicleInformationWidget *vi_widget_;
      DVLWidget *dvl_widget_;
      rviz_common::ros_integration::RosNodeAbstractionIface::WeakPtr rviz_ros_node_;
      std::string attitude_topic_name_;
      std::string odometry_topic_name_;
      std::string ping_topic_name_;
      std::string depth_topic_name_;
      // DVL altitude topic used to populate the Alt (ping) display
    };

  } // namespace displays

} // namespace rviz_hrim_plugin_

#endif // RVIZ_AERIAL_PLUGINS__DISPLAYS__FLIGHTINFO__FLIGHTINFO_DISPLAY_HPP_
