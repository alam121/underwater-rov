#ifndef BATMAN_INTERFACE__BATMAN_INTERFACE_COMPONENT_HPP_
#define BATMAN_INTERFACE__BATMAN_INTERFACE_COMPONENT_HPP_

#include <rclcpp/rclcpp.hpp>
#include "udp_server.hpp"

#include <batman_msgs/msg/in_packet.hpp>
#include <batman_msgs/msg/out_packet.hpp>
#include <batman_msgs/msg/pid_status.hpp>
#include <batman/packet.h>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <std_srvs/srv/trigger.hpp>

#include <memory>
#include <string>
#include <cstdint>
#include <vector>
#include <mutex>

namespace batman
{

    // Component declaration
    class BatmanInterfaceComponent : public rclcpp::Node
    {
    public:
        explicit BatmanInterfaceComponent(const rclcpp::NodeOptions &options);

    private:
        // Subscriptions
        rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr subJoystick_;
        rclcpp::Subscription<batman_msgs::msg::InPacket>::SharedPtr subServosInput_;
        rclcpp::Subscription<std_msgs::msg::UInt16>::SharedPtr subButtonsMask_;
        rclcpp::Subscription<batman_msgs::msg::OutPacket>::SharedPtr depth_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr roll_pid_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr depth_pid_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr pitch_pid_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr yaw_pid_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr set_depth_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr set_pitch_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr set_roll_subscription_;
        rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr set_yaw_subscription_;

        // Publishers
        rclcpp::Publisher<batman_msgs::msg::OutPacket>::SharedPtr pubOutPacket_;
        rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pubImu_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pubDVL_;
        rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubDVLOdom_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pubDVLAltitude_;
        rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr pubDVLStatus_;
        rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pubDRPose_;
        // Publish depth in meters as Float32 for compatibility with scripts
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pubDepth_;
        rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pubDesiredPitch_;
        rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
        // Publish compact buttons mask so other components (UI) can observe
        // joystick button changes originating from this node
        rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr buttons_mask_pub_;
        // Publish PID status from Teensy
        rclcpp::Publisher<batman_msgs::msg::PIDStatus>::SharedPtr pid_status_pub_;

        // Services
        rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr zero_depth_service_;

        // Callbacks
        void subJoystickCb(sensor_msgs::msg::Joy::SharedPtr &&msg);
        void subServosInputCb(batman_msgs::msg::InPacket::SharedPtr &&msg);
        void udpCb(const batman::UDPServer::UDPMsg &msg);
        void depthCallback(const batman_msgs::msg::OutPacket::SharedPtr msg);
        void rollPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
        void depthPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
        void pitchPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
        void yawPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg);
        void setDepthCallback(const std_msgs::msg::Float32::SharedPtr msg);
        void setPitchCallback(const std_msgs::msg::Float32::SharedPtr msg);
        void setRollCallback(const std_msgs::msg::Float32::SharedPtr msg);
        void setYawCallback(const std_msgs::msg::Float32::SharedPtr msg);
        void trimUpdateTimerCb();

        // Service callbacks
        void zeroDepthCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                               std::shared_ptr<std_srvs::srv::Trigger::Response> response);

        // Helper functions
        uint16_t calculateChecksum(const uint8_t *data, size_t length);
        void parseTeensyPacket(const std::vector<uint8_t> &data);
        void sendPIDToTeensy(uint8_t id, float p, float i, float d);

        // State
        std::unique_ptr<batman::UDPServer> udp_;
        uint64_t t0_;
        std::mutex msgMtx_;
        uint16_t latest_buttons_mask_ = 0;
        std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadBoat_;
        std::vector<uint8_t> servoBuffer_;

        // Latest PID values
        float roll_p_ = 0.0f, roll_i_ = 0.0f, roll_d_ = 0.0f;
        float depth_p_ = 0.0f, depth_i_ = 0.0f, depth_d_ = 0.0f;
        float pitch_p_ = 0.0f, pitch_i_ = 0.0f, pitch_d_ = 0.0f;
        float yaw_p_ = 0.0f, yaw_i_ = 0.0f, yaw_d_ = 0.0f;

        // Joystick state variables
        float yawAxis_ = 0.0f;
        float pitchAxis_ = 0.0f;
        float rollAxis_ = 0.0f;

        // Servo trim parameters (runtime adjustable)
        float servoTrim1_ = 0.0f; // yaw/main wing
        float servoTrim2_ = 0.0f; // pitch/tail 1
        float servoTrim3_ = 0.0f; // roll/tail 2
        float servoTrim4_ = 0.0f; // tail 3 (reserved)

        float lastServoTrim1_ = 0.0f;
        float lastServoTrim2_ = 0.0f;
        float lastServoTrim3_ = 0.0f;
        float lastServoTrim4_ = 0.0f;

        rclcpp::TimerBase::SharedPtr trim_update_timer_;

        // Flag to enable direct joystick mode (bypasses servos_input topic)
        bool direct_joystick_mode_ = true;

        // Depth zero offset
        float depth_offset_ = 0.0f;
        float latest_depth_ = 0.0f;

        // Previous PID status to detect changes
        uint8_t previous_pid_status_ = 0xFF;
    };

} // namespace batman

#endif // BATMAN_INTERFACE__BATMAN_INTERFACE_COMPONENT_HPP_
