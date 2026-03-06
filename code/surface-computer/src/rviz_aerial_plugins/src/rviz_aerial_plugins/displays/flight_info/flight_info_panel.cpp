#include "rviz_aerial_plugins/displays/flight_info/flight_info_panel.hpp"
#include "rviz_aerial_plugins/displays/flight_info/compass_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/attitude_display_indicator_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/vehicle_information_widget.hpp"
#include "rviz_aerial_plugins/displays/flight_info/dvl_widget.hpp"
#include "rviz_common/load_resource.hpp"
#include <batman_msgs/msg/out_packet.hpp>
#include <batman_msgs/msg/in_packet.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <QDebug>
#include "batman_msgs/msg/out_packet.hpp"
#include "batman_msgs/msg/in_packet.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/u_int16.hpp>
// Shared packet definitions (button bit masks)
#include "batman/packet.h"

namespace rviz_aerial_plugins
{
    namespace displays
    {

        FlighInfoDisplay::FlighInfoDisplay(QWidget *parent)
            : rviz_common::Panel(parent), rviz_ros_node_()
        {
            // Set topic names
            // Now use the raw out_packet topic that contains depth/ping/leak in one message
            odometry_topic_name_ = "/out_packet";
            attitude_topic_name_ = "/imu";
            ping_topic_name_ = "/out_packet";
            depth_topic_name_ = "/depth";
        }

        FlighInfoDisplay::~FlighInfoDisplay() = default;

        void FlighInfoDisplay::onInitialize()
        {
            rviz_ros_node_ = getDisplayContext()->getRosNodeAbstraction();

            compass_widget_ = new CompassWidget();
            adi_widget_ = new ADIWidget();
            vi_widget_ = new VehicleInformationWidget();
            dvl_widget_ = new DVLWidget();

            // Set fixed size policies to prevent expansion
            compass_widget_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
            adi_widget_->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);

            // Set maximum sizes to enforce the size limits
            compass_widget_->setMaximumSize(100, 100);
            adi_widget_->setMaximumSize(100, 100);

            QGridLayout *grid = new QGridLayout;
            grid->addWidget(compass_widget_, 0, 0, 1, 1, Qt::AlignCenter); // Center align the compass
            grid->addWidget(adi_widget_, 0, 1, 1, 1, Qt::AlignCenter);     // Center align the ADI
            grid->addWidget(vi_widget_, 1, 0, 1, 2);                       // Place vi_widget spanning two columns starting from row 1
            grid->addWidget(dvl_widget_, 2, 0, 1, 2);                      // Place dvl_widget spanning two columns starting from row 2

            setLayout(grid);
            subscribe2topics();
        }

        void FlighInfoDisplay::subscribe2topics()
        {
            vehicle_attitude_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<sensor_msgs::msg::Imu>(
                "/imu", 10, [this](const sensor_msgs::msg::Imu::SharedPtr msg)
                {
                    geometry_msgs::msg::Quaternion q = msg->orientation;
                    double yaw, pitch, roll;
                    tf2::getEulerYPR(q, yaw, pitch, roll);

                    compass_widget_->setAngle(yaw * 180 / M_PI);
            compass_widget_->update();
            adi_widget_->setPitch(pitch * 180 / M_PI);
            adi_widget_->setRoll(roll * 180 / M_PI);
            vi_widget_->setCurrentRoll(roll * 180 / M_PI);
            vi_widget_->setPitch(pitch * 180 / M_PI);
            adi_widget_->update(); });

            vehicle_odometry_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<batman_msgs::msg::OutPacket>(
                odometry_topic_name_, 10, [this](const batman_msgs::msg::OutPacket::SharedPtr msg)
                {
                    if (!msg) return;
                    // OutPacket stores temperature in centi-degrees
                    float temp_c = static_cast<float>(msg->temperature) * 0.01f;
                    vi_widget_->setGroundSpeed(temp_c);
                    vi_widget_->update(); });

            // Subscribe to zeroed depth topic
            depth_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<std_msgs::msg::Float32>(
                depth_topic_name_, 10, [this](const std_msgs::msg::Float32::SharedPtr msg)
                {
                    if (!msg) return;
                    vi_widget_->setAlt(msg->data);
                    vi_widget_->update(); });

            // Front ping (map to Fwd display)
            ping_distance_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<batman_msgs::msg::OutPacket>(
                ping_topic_name_, 10, [this](const batman_msgs::msg::OutPacket::SharedPtr msg)
                {
                    if (!msg) return;
                    // ping_distance_mm is in mm
                    float ping_distance = static_cast<float>(msg->ping_distance_mm);
                    float ping_confidence = static_cast<float>(msg->ping_confidence);
                    vi_widget_->setPing2Info(ping_distance, ping_confidence);
                    vi_widget_->update(); });

            // Subscribe to compact buttons mask for UI feedback (buttons still control the widget inputs)
            // Use reliable QoS to match the publisher in atl_passthrough
            buttons_mask_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<std_msgs::msg::UInt16>(
                "/joy/buttons_mask", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
                [this](const std_msgs::msg::UInt16::SharedPtr msg)
                {
                    if (!msg)
                        return;
                    uint16_t current = static_cast<uint16_t>(msg->data);
                    uint16_t newly_pressed = static_cast<uint16_t>(current & (~last_buttons_mask_));
                    //
                    // bit0 -> enable ROLL, bit1 -> disable ROLL
                    if (newly_pressed & Batman::BUTTON_ROLL_ENABLE)
                    {
                        vi_widget_->setRollStatus(true);
                        vi_widget_->update();
                    }
                    if (newly_pressed & Batman::BUTTON_ROLL_DISABLE)
                    {
                        vi_widget_->setRollStatus(false);
                        vi_widget_->update();
                    }

                    // bit2 -> enable DEPTH, bit3 -> disable DEPTH
                    if (newly_pressed & Batman::BUTTON_DEPTH_ENABLE)
                    {
                        vi_widget_->setDepthStatus(true);
                        vi_widget_->setPitchStatus(true); // cascaded with depth
                        vi_widget_->update();
                    }
                    if (newly_pressed & Batman::BUTTON_DEPTH_DISABLE)
                    {
                        vi_widget_->setDepthStatus(false);
                        vi_widget_->setPitchStatus(false); // cascaded with depth
                        vi_widget_->update();
                    }

                    // bit4 -> enable PITCH, bit5 -> disable PITCH
                    if (newly_pressed & Batman::BUTTON_PITCH_ENABLE)
                    {
                        vi_widget_->setPitchStatus(true);
                        vi_widget_->update();
                    }
                    if (newly_pressed & Batman::BUTTON_PITCH_DISABLE)
                    {
                        vi_widget_->setPitchStatus(false);
                        vi_widget_->update();
                    }

                    // bit6 -> enable YAW, bit7 -> disable YAW
                    if (newly_pressed & Batman::BUTTON_YAW_ENABLE)
                    {
                        vi_widget_->setYawStatus(true);
                        vi_widget_->update();
                    }
                    if (newly_pressed & Batman::BUTTON_YAW_DISABLE)
                    {
                        vi_widget_->setYawStatus(false);
                        vi_widget_->update();
                    }

                    last_buttons_mask_ = current;
                });

            // Subscribe to PID status from Teensy as ground truth for controller states
            // This overrides any button-based status updates with the actual Teensy state
            pid_status_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<batman_msgs::msg::PIDStatus>(
                "/pid_status", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
                [this](const batman_msgs::msg::PIDStatus::SharedPtr msg)
                {
                    if (!msg)
                        return;

                    // Update PID status indicators using Teensy as ground truth
                    vi_widget_->setRollStatus(msg->roll_enabled);
                    vi_widget_->setDepthStatus(msg->depth_enabled);
                    vi_widget_->setPitchStatus(msg->pitch_enabled);
                    vi_widget_->setYawStatus(msg->yaw_enabled);
                    vi_widget_->update();
                }); // Secondary ping (keep as ping2 to show additional sonar if present)
            ping2_distance_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<batman_msgs::msg::OutPacket>(
                "/ping2", 10, [this](const batman_msgs::msg::OutPacket::SharedPtr msg)
                {
                    if (!msg) return;
                    float ping2_distance = static_cast<float>(msg->ping_distance_mm);
                    float ping2_confidence = static_cast<float>(msg->ping_confidence);
                    vi_widget_->setPingInfo(ping2_distance, ping2_confidence); // keep last ping as additional info
                    vi_widget_->update(); });

            // (Removed dvl_altitude subscription) Alt is taken from /depth topic

            // Subscribe to servo inputs using best-effort QoS so it is compatible
            // with the joystick/servo publisher which uses SensorData/best-effort QoS.
            // Keep the servos_input subscription for other uses, but do NOT use it
            // to toggle roll controller state. Roll enable/disable is handled
            // exclusively via /joy/buttons_mask to avoid duplicate control paths.
            servos_input_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<batman_msgs::msg::InPacket>(
                "/servos_input", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(), [this](const batman_msgs::msg::InPacket::SharedPtr msg)
                {
                    // Intentionally left empty: do not toggle roll from servos_input.
                    (void)msg; });

            dvl_velocity_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<geometry_msgs::msg::Twist>(
                "/dvl_velocity", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg)
                {
                    // DVL now publishes floats in m/s. Display with 3 decimal places.
                    // Also update DVL widget
                    dvl_widget_->setVelocity(msg->linear.x, msg->linear.y, msg->linear.z);
                    dvl_widget_->updateDisplay();
                    RCLCPP_DEBUG(rviz_ros_node_.lock()->get_raw_node()->get_logger(),
                                 "Received DVL velocity: %.3f, %.3f, %.3f", msg->linear.x, msg->linear.y, msg->linear.z); });

            // DVL altitude: subscribe and map to the Alt display (ping label). Assume topic publishes Float32 meters
            dvl_altitude_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<std_msgs::msg::Float32>(
                "/dvl_altitude", 10, [this](const std_msgs::msg::Float32::SharedPtr msg)
                {
                    // setPingInfo expects distance in millimeters; convert meters -> mm
                    float alt_m = msg->data;
                    float alt_mm = alt_m * 1000.0f;
                    // Use confidence 1.0 for now
                    vi_widget_->setPingInfo(alt_mm, 1.0f);
                    vi_widget_->update();
                    // Also update DVL widget
                    dvl_widget_->setAltitude(alt_m);
                    dvl_widget_->updateDisplay();
                    RCLCPP_DEBUG(rviz_ros_node_.lock()->get_raw_node()->get_logger(),
                                 "Received DVL altitude: %.3f m", alt_m); });

            // DVL status
            dvl_status_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<std_msgs::msg::UInt16>(
                "/dvl_status", 10, [this](const std_msgs::msg::UInt16::SharedPtr msg)
                {
                    dvl_widget_->setStatus(msg->data);
                    dvl_widget_->updateDisplay();
                    RCLCPP_DEBUG(rviz_ros_node_.lock()->get_raw_node()->get_logger(),
                                 "Received DVL status: 0x%04X", msg->data); });

            // DVL dead reckoning pose
            dvl_dr_pose_sub_ = rviz_ros_node_.lock()->get_raw_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/dvl_dr_pose", 10, [this](const geometry_msgs::msg::PoseStamped::SharedPtr msg)
                {
                    // Extract position
                    dvl_widget_->setDRPosition(
                        msg->pose.position.x,
                        msg->pose.position.y,
                        msg->pose.position.z);

                    // Extract orientation (convert quaternion to Euler angles in degrees)
                    tf2::Quaternion q(
                        msg->pose.orientation.x,
                        msg->pose.orientation.y,
                        msg->pose.orientation.z,
                        msg->pose.orientation.w);
                    double roll, pitch, yaw;
                    tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);

                    dvl_widget_->setDROrientation(
                        roll * 180.0 / M_PI,
                        pitch * 180.0 / M_PI,
                        yaw * 180.0 / M_PI);

                    dvl_widget_->updateDisplay();
                    RCLCPP_DEBUG(rviz_ros_node_.lock()->get_raw_node()->get_logger(),
                                 "Received DVL DR pose: pos(%.2f,%.2f,%.2f) ori(%.1f,%.1f,%.1f)",
                                 msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
                                 roll * 180.0 / M_PI, pitch * 180.0 / M_PI, yaw * 180.0 / M_PI); });

            RCLCPP_INFO(rviz_ros_node_.lock()->get_raw_node()->get_logger(),
                        "FlighInfoDisplay: Subscribed to topics including velocity and pitch.");
        }

    } // namespace displays
} // namespace rviz_aerial_plugins

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rviz_aerial_plugins::displays::FlighInfoDisplay, rviz_common::Panel)
