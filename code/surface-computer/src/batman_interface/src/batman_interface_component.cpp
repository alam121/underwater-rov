#include "batman_interface/batman_interface_component.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>

#include "batman_interface/udp_server.hpp"

#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <exception>
#include <cerrno>
#include <utility>
#include <cmath>
#include <batman_msgs/msg/out_packet.hpp>
#include <batman_msgs/msg/in_packet.hpp>
#include <batman/packet.h>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <cstddef>

using std::string;

// Compile-time flag to enable/disable printing of DVL values for debugging.
constexpr static bool DVL_DEBUG_PRINT = false;

namespace batman
{

    // ///////////////////
    // Interface Component
    // ///////////////////
    BatmanInterfaceComponent::BatmanInterfaceComponent(const rclcpp::NodeOptions &options)
        : Node("batman_interface", options),
          udp_(std::make_unique<batman::UDPServer>(false))
    {

        // Create the subscriptions
        rclcpp::QoS inputQoS = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
        subServosInput_ = create_subscription<batman_msgs::msg::InPacket>(
            "servos_input", inputQoS,
            [this](batman_msgs::msg::InPacket::SharedPtr msg)
            {
                this->subServosInputCb(std::move(msg));
            });

        // Subscribe to compact button mask published by joystick node (bits 0..15)
        subButtonsMask_ = create_subscription<std_msgs::msg::UInt16>(
            "joy/buttons_mask", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
            [this](std_msgs::msg::UInt16::SharedPtr m)
            {
                std::lock_guard<std::mutex> lck(msgMtx_);
                latest_buttons_mask_ = static_cast<uint16_t>(m->data & 0xFFFF);
            });

        // Create the publishers with custom QoS for sensor data
        auto sensorQoS = rclcpp::QoS(rclcpp::KeepLast(5))
                             .reliable()
                             .durability_volatile();

        // Publish raw OutPacket for downstream consumers
        pubOutPacket_ = create_publisher<batman_msgs::msg::OutPacket>(
            "out_packet", sensorQoS);

        pubImu_ = create_publisher<sensor_msgs::msg::Imu>(
            "imu", sensorQoS);

        pubDVL_ = create_publisher<geometry_msgs::msg::Twist>(
            "dvl_velocity", sensorQoS);
        pubDVLOdom_ = create_publisher<nav_msgs::msg::Odometry>(
            "dvl_odom", sensorQoS);
        pubDVLAltitude_ = create_publisher<std_msgs::msg::Float32>(
            "dvl_altitude", sensorQoS);
        // Publish DVL status as UInt16
        pubDVLStatus_ = create_publisher<std_msgs::msg::UInt16>(
            "dvl_status", sensorQoS);
        // Publish DR pose as PoseStamped
        pubDRPose_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            "dvl_dr_pose", sensorQoS);
        // Publish depth (meters) as Float32 so scripts can subscribe to /depth
        pubDepth_ = create_publisher<std_msgs::msg::Float32>(
            "depth", sensorQoS);

        // Publish compact buttons mask so UI and other nodes see hardware button presses
        buttons_mask_pub_ = create_publisher<std_msgs::msg::UInt16>(
            "joy/buttons_mask", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        // Publish PID status from Teensy
        pid_status_pub_ = create_publisher<batman_msgs::msg::PIDStatus>(
            "pid_status", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());

        // Publisher for desired pitch (PID output) from Teensy
        pubDesiredPitch_ = create_publisher<std_msgs::msg::Float32>("desired_pitch", rclcpp::SystemDefaultsQoS());

        // Publisher for the Marker message
        marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/depth_marker", 100);

        // Service for zeroing depth
        zero_depth_service_ = this->create_service<std_srvs::srv::Trigger>(
            "zero_depth",
            std::bind(&BatmanInterfaceComponent::zeroDepthCallback, this, std::placeholders::_1, std::placeholders::_2));

        // UDP parameters (default values)
        struct UdpParams
        {
            std::string teensy_ip{"192.168.2.11"};
            uint16_t send_port{1560};
            uint16_t receive_port{1561};
            uint32_t receive_buffer_size{1024};
        } udp_params;

        try
        {
            udp_->init(
                udp_params.receive_buffer_size,
                udp_params.send_port,
                udp_params.teensy_ip,
                udp_params.receive_port,
                "");
            RCLCPP_INFO(this->get_logger(), "UDPServer initialized: send=%s:%u recv_port=%u buf=%u",
                        udp_params.teensy_ip.c_str(), udp_params.send_port, udp_params.receive_port, udp_params.receive_buffer_size);
        }
        catch (const std::exception &ex)
        {
            RCLCPP_ERROR(this->get_logger(), "UDPServer init failed: %s", ex.what());
        }

        udp_->subscribe(
            [this](const UDPServer::UDPMsg &msg)
            {
                udpCb(msg);
            });

        // Subscribe to raw OutPacket to update visualization marker
        depth_subscription_ = this->create_subscription<batman_msgs::msg::OutPacket>(
            "out_packet",
            rclcpp::SensorDataQoS().keep_last(100),
            std::bind(&BatmanInterfaceComponent::depthCallback, this, std::placeholders::_1));

        // Subscribe to PID values and send them over UDP
        roll_pid_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "roll_pid_values", 10,
            std::bind(&BatmanInterfaceComponent::rollPIDCallback, this, std::placeholders::_1));

        depth_pid_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "depth_pid_values", 10,
            std::bind(&BatmanInterfaceComponent::depthPIDCallback, this, std::placeholders::_1));

        pitch_pid_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "pitch_pid_values", 10,
            std::bind(&BatmanInterfaceComponent::pitchPIDCallback, this, std::placeholders::_1));

        yaw_pid_subscription_ = create_subscription<std_msgs::msg::Float32MultiArray>(
            "yaw_pid_values", 10,
            std::bind(&BatmanInterfaceComponent::yawPIDCallback, this, std::placeholders::_1));

        // Subscribe to Desired Depth/Pitch/Roll/Yaw setpoints
        set_depth_subscription_ = create_subscription<std_msgs::msg::Float32>(
            "set_depth", 10,
            std::bind(&BatmanInterfaceComponent::setDepthCallback, this, std::placeholders::_1));

        set_pitch_subscription_ = create_subscription<std_msgs::msg::Float32>(
            "set_pitch", 10,
            std::bind(&BatmanInterfaceComponent::setPitchCallback, this, std::placeholders::_1));

        set_roll_subscription_ = create_subscription<std_msgs::msg::Float32>(
            "set_roll_angle", 10,
            std::bind(&BatmanInterfaceComponent::setRollCallback, this, std::placeholders::_1));

        set_yaw_subscription_ = create_subscription<std_msgs::msg::Float32>(
            "set_yaw", 10,
            std::bind(&BatmanInterfaceComponent::setYawCallback, this, std::placeholders::_1));

        // Pre-allocate servo buffer
        servoBuffer_.resize(sizeof(Batman::InPacket));
        servoBuffer_.shrink_to_fit();

        // Initialize t0_
        t0_ = this->now().nanoseconds();

        // Declare servo trim parameters (runtime adjustable)
        this->declare_parameter<float>("servoTrim1", 0.0);
        this->declare_parameter<float>("servoTrim2", 0.0);
        this->declare_parameter<float>("servoTrim3", 0.0);
        this->declare_parameter<float>("servoTrim4", 0.0);
        this->declare_parameter<bool>("direct_joystick_mode", true);

        // Get initial parameter values
        servoTrim1_ = this->get_parameter("servoTrim1").as_double();
        servoTrim2_ = this->get_parameter("servoTrim2").as_double();
        servoTrim3_ = this->get_parameter("servoTrim3").as_double();
        servoTrim4_ = this->get_parameter("servoTrim4").as_double();
        direct_joystick_mode_ = this->get_parameter("direct_joystick_mode").as_bool();

        // Initialize "last" values to detect changes
        lastServoTrim1_ = servoTrim1_;
        lastServoTrim2_ = servoTrim2_;
        lastServoTrim3_ = servoTrim3_;
        lastServoTrim4_ = servoTrim4_;

        // Initialize axis values
        yawAxis_ = 0.0f;
        pitchAxis_ = 0.0f;
        rollAxis_ = 0.0f;

        // Subscribe to joystick if direct mode is enabled
        if (direct_joystick_mode_)
        {
            subJoystick_ = create_subscription<sensor_msgs::msg::Joy>(
                "joy", rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
                [this](sensor_msgs::msg::Joy::SharedPtr msg)
                {
                    this->subJoystickCb(std::move(msg));
                });

            // Create a 1-second timer to check for parameter updates
            trim_update_timer_ = this->create_wall_timer(
                std::chrono::seconds(1),
                std::bind(&BatmanInterfaceComponent::trimUpdateTimerCb, this));

            RCLCPP_INFO(get_logger(), "Batman Interface Node started in DIRECT JOYSTICK MODE");
            RCLCPP_INFO(get_logger(), "Servo trims: [%.3f, %.3f, %.3f, %.3f]",
                        servoTrim1_, servoTrim2_, servoTrim3_, servoTrim4_);
        }
        else
        {
            RCLCPP_INFO(get_logger(), "Batman Interface Node started in PASSTHROUGH MODE (subscribing to /servos_input)");
        }
    }

    //////////////////
    // UDP Msg Receive
    //////////////////
    void BatmanInterfaceComponent::udpCb(const UDPServer::UDPMsg &msg)
    {
        constexpr std::size_t expectedMsgLen = sizeof(Batman::OutPacket);
        constexpr std::size_t expectedNoHeaderLen = expectedMsgLen - 2;

        if (msg.data.size() == expectedMsgLen || msg.data.size() == expectedNoHeaderLen)
        {
            parseTeensyPacket(msg.data);
            return;
        }

        RCLCPP_ERROR(
            get_logger(), "Teensy UDP message has unexpected size. Expected %zu or %zu bytes, received %zu bytes.",
            expectedMsgLen, expectedNoHeaderLen, msg.data.size());
    }

    // Forward roll PID gains to Teensy
    void BatmanInterfaceComponent::rollPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (!msg || msg->data.size() < 3)
        {
            RCLCPP_WARN(this->get_logger(), "Roll PID message too short");
            return;
        }
        float p = msg->data[0];
        float i = msg->data[1];
        float d = msg->data[2];

        RCLCPP_INFO(this->get_logger(), "Forwarding Roll PID to Teensy - P: %.5f I: %.5f D: %.5f", p, i, d);

        roll_p_ = p;
        roll_i_ = i;
        roll_d_ = d;
        sendPIDToTeensy(Batman::PID_ID_ROLL, p, i, d);
    }

    // Forward depth PID gains to Teensy
    void BatmanInterfaceComponent::depthPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (!msg || msg->data.size() < 3)
        {
            RCLCPP_WARN(this->get_logger(), "Depth PID message too short");
            return;
        }
        float p = msg->data[0];
        float i = msg->data[1];
        float d = msg->data[2];

        RCLCPP_INFO(this->get_logger(), "Forwarding Depth PID to Teensy - P: %.5f I: %.5f D: %.5f", p, i, d);

        depth_p_ = p;
        depth_i_ = i;
        depth_d_ = d;
        sendPIDToTeensy(Batman::PID_ID_DEPTH, p, i, d);
    }

    // Forward pitch PID gains to Teensy
    void BatmanInterfaceComponent::pitchPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (!msg || msg->data.size() < 3)
        {
            RCLCPP_WARN(this->get_logger(), "Pitch PID message too short");
            return;
        }
        float p = msg->data[0];
        float i = msg->data[1];
        float d = msg->data[2];

        RCLCPP_INFO(this->get_logger(), "Forwarding Pitch PID to Teensy - P: %.5f I: %.5f D: %.5f", p, i, d);

        pitch_p_ = p;
        pitch_i_ = i;
        pitch_d_ = d;
        sendPIDToTeensy(Batman::PID_ID_PITCH, p, i, d);
    }

    // Forward yaw PID gains to Teensy
    void BatmanInterfaceComponent::yawPIDCallback(const std_msgs::msg::Float32MultiArray::SharedPtr msg)
    {
        if (!msg || msg->data.size() < 3)
        {
            RCLCPP_WARN(this->get_logger(), "Yaw PID message too short");
            return;
        }
        float p = msg->data[0];
        float i = msg->data[1];
        float d = msg->data[2];

        RCLCPP_INFO(this->get_logger(), "Forwarding Yaw PID to Teensy - P: %.5f I: %.5f D: %.5f", p, i, d);

        yaw_p_ = p;
        yaw_i_ = i;
        yaw_d_ = d;
        sendPIDToTeensy(Batman::PID_ID_YAW, p, i, d);
    }

    // Forward desired depth setpoint to Teensy
    void BatmanInterfaceComponent::setDepthCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        if (!msg)
            return;
        float depth = msg->data;
        RCLCPP_INFO(this->get_logger(), "Forwarding Desired Depth to Teensy: %.3f", depth);

        std::vector<uint8_t> buffer(1 + sizeof(float));
        buffer[0] = Batman::SETPOINT_ID_DEPTH;
        memcpy(buffer.data() + 1, &depth, sizeof(float));
        udp_->sendMsg(buffer);
    }

    // Forward desired pitch setpoint to Teensy
    void BatmanInterfaceComponent::setPitchCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        if (!msg)
            return;
        float pitch = msg->data;
        RCLCPP_INFO(this->get_logger(), "Forwarding Desired Pitch to Teensy: %.3f", pitch);

        std::vector<uint8_t> buffer(1 + sizeof(float));
        buffer[0] = Batman::SETPOINT_ID_PITCH;
        memcpy(buffer.data() + 1, &pitch, sizeof(float));
        udp_->sendMsg(buffer);
    }

    // Forward desired roll angle to Teensy
    void BatmanInterfaceComponent::setRollCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        if (!msg)
            return;
        float roll = msg->data;
        RCLCPP_INFO(this->get_logger(), "Forwarding Desired Roll to Teensy: %.3f", roll);

        std::vector<uint8_t> buffer(1 + sizeof(float));
        buffer[0] = Batman::SETPOINT_ID_ROLL;
        memcpy(buffer.data() + 1, &roll, sizeof(float));
        udp_->sendMsg(buffer);
    }

    // Forward desired yaw angle to Teensy
    void BatmanInterfaceComponent::setYawCallback(const std_msgs::msg::Float32::SharedPtr msg)
    {
        if (!msg)
            return;
        float yaw = msg->data;
        RCLCPP_INFO(this->get_logger(), "Forwarding Desired Yaw to Teensy: %.3f", yaw);

        std::vector<uint8_t> buffer(1 + sizeof(float));
        buffer[0] = Batman::SETPOINT_ID_YAW;
        memcpy(buffer.data() + 1, &yaw, sizeof(float));
        udp_->sendMsg(buffer);
    }

    // Zero depth offset to current reading
    void BatmanInterfaceComponent::zeroDepthCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                                     std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        (void)request; // unused
        depth_offset_ = latest_depth_;
        response->success = true;
        response->message = "Depth zeroed to " + std::to_string(depth_offset_) + " meters";
        RCLCPP_INFO(this->get_logger(), "Depth zeroed to %.3f meters", depth_offset_);
    }

    // Helper to package and send PID parameters over UDP
    void BatmanInterfaceComponent::sendPIDToTeensy(uint8_t id, float p, float i, float d)
    {
        if (!udp_)
        {
            RCLCPP_ERROR(this->get_logger(), "UDP server not initialized, cannot send PID");
            return;
        }

        std::vector<uint8_t> buffer(1 + 3 * sizeof(float));
        buffer[0] = id;
        std::size_t off = 1;
        memcpy(buffer.data() + off, &p, sizeof(float));
        off += sizeof(float);
        memcpy(buffer.data() + off, &i, sizeof(float));
        off += sizeof(float);
        memcpy(buffer.data() + off, &d, sizeof(float));

        udp_->sendMsg(buffer);
    }

    //////////////////
    // Parse Teensy Packet
    //////////////////
    void BatmanInterfaceComponent::parseTeensyPacket(const std::vector<uint8_t> &data)
    {
        constexpr std::size_t full_len = sizeof(Batman::OutPacket);
        constexpr std::size_t no_header_len = full_len - 2;

        std::vector<uint8_t> checksumBuffer;
        const uint8_t *checksumData = nullptr;
        size_t checksumLength = 0;

        if (data.size() == full_len)
        {
            if (data[0] == 0xAA)
            {
                checksumData = data.data();
                checksumLength = data.size() - sizeof(uint16_t);
            }
            else
            {
                RCLCPP_ERROR(this->get_logger(), "Full-size packet (len=%zu) has unexpected header byte 0x%02X",
                             data.size(), static_cast<unsigned int>(data[0]));
                return;
            }
        }
        else if (data.size() == no_header_len)
        {
            checksumBuffer.resize(full_len);
            checksumBuffer[0] = 0xAA;
            checksumBuffer[1] = 0x01;
            std::copy(data.begin(), data.end(), checksumBuffer.begin() + 2);
            checksumData = checksumBuffer.data();
            checksumLength = checksumBuffer.size() - sizeof(uint16_t);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "Unexpected packet length %zu", data.size());
            return;
        }

        // Extract and validate checksum
        const uint8_t *checksum_source = checksumData;
        uint16_t received_checksum = checksum_source[checksumLength] | (checksum_source[checksumLength + 1] << 8);
        uint16_t calculated_checksum = calculateChecksum(checksumData, checksumLength);

        if (calculated_checksum != received_checksum)
        {
            RCLCPP_WARN(this->get_logger(), "Checksum mismatch: calc=0x%04X recv=0x%04X len=%zu",
                        calculated_checksum, received_checksum, data.size());
            return;
        }

        const Batman::OutPacket *packet = reinterpret_cast<const Batman::OutPacket *>(checksumData);
        const auto tNow = now();

        ///////////
        // IMU Data
        sensor_msgs::msg::Imu imuMsg;
        imuMsg.header.stamp = tNow;
        imuMsg.header.frame_id = "imu_link";

        // Convert from compressed format
        imuMsg.linear_acceleration.x = packet->ax * 0.001f;
        imuMsg.linear_acceleration.y = packet->ay * 0.001f;
        imuMsg.linear_acceleration.z = packet->az * 0.001f;
        imuMsg.angular_velocity.x = packet->wx * 0.1f;
        imuMsg.angular_velocity.y = packet->wy * 0.1f;
        imuMsg.angular_velocity.z = packet->wz * 0.1f;
        imuMsg.orientation.x = packet->q1 * 0.0001f;
        imuMsg.orientation.y = packet->q2 * 0.0001f;
        imuMsg.orientation.z = packet->q3 * 0.0001f;
        imuMsg.orientation.w = packet->q4 * 0.0001f;
        pubImu_->publish(std::move(imuMsg));

        // Publish raw OutPacket
        batman_msgs::msg::OutPacket outMsg;
        outMsg.header = packet->header;
        outMsg.version = packet->version;
        outMsg.ax = packet->ax;
        outMsg.ay = packet->ay;
        outMsg.az = packet->az;
        outMsg.wx = packet->wx;
        outMsg.wy = packet->wy;
        outMsg.wz = packet->wz;
        outMsg.q1 = packet->q1;
        outMsg.q2 = packet->q2;
        outMsg.q3 = packet->q3;
        outMsg.q4 = packet->q4;
        outMsg.depth = packet->depth;
        outMsg.temperature = packet->temperature;
        outMsg.ping_distance_mm = packet->ping_distance_mm;
        outMsg.ping_confidence = packet->ping_confidence;
        outMsg.leak = packet->leak != 0;
        outMsg.dvl_vx_mmps = packet->dvl_vx_mmps;
        outMsg.dvl_vy_mmps = packet->dvl_vy_mmps;
        outMsg.dvl_vz_mmps = packet->dvl_vz_mmps;
        outMsg.dvl_altitude = packet->dvl_altitude;
        outMsg.dvl_fom = packet->dvl_fom;
        outMsg.dvl_valid = packet->dvl_valid != 0;
        outMsg.dvl_status = packet->dvl_status;
        outMsg.dvl_time_ms = packet->dvl_time_ms;
        outMsg.dr_x_cm = packet->dr_x_cm;
        outMsg.dr_y_cm = packet->dr_y_cm;
        outMsg.dr_z_cm = packet->dr_z_cm;
        outMsg.dr_roll_cdeg = packet->dr_roll_cdeg;
        outMsg.dr_pitch_cdeg = packet->dr_pitch_cdeg;
        outMsg.dr_yaw_cdeg = packet->dr_yaw_cdeg;
        outMsg.dr_time_ms = packet->dr_time_ms;
        outMsg.desired_pitch_cmd = packet->desired_pitch_cmd;
        outMsg.pid_status = packet->pid_status;
        outMsg.checksum = packet->checksum;
        pubOutPacket_->publish(outMsg);

        // Also publish a simple /depth topic (meters) for compatibility with
        // scripts that expect a Float32 depth message (e.g. sysid_depth_controller.py)
        std_msgs::msg::Float32 depth_msg;
        depth_msg.data = static_cast<float>(packet->depth) * 0.01f;
        latest_depth_ = depth_msg.data;
        depth_msg.data -= depth_offset_;
        pubDepth_->publish(depth_msg);

        // DVL Data
        float dvl_vx = static_cast<float>(packet->dvl_vx_mmps) * 0.001f;
        float dvl_vy = static_cast<float>(packet->dvl_vy_mmps) * 0.001f;
        float dvl_vz = static_cast<float>(packet->dvl_vz_mmps) * 0.001f;

        geometry_msgs::msg::Twist dvlMsg;
        dvlMsg.linear.x = dvl_vx;
        dvlMsg.linear.y = dvl_vy;
        dvlMsg.linear.z = dvl_vz;
        // Include angular velocity from the IMU (same data used for /imu topic)
        dvlMsg.angular.x = packet->wx * 0.1f;
        dvlMsg.angular.y = packet->wy * 0.1f;
        dvlMsg.angular.z = packet->wz * 0.1f;
        pubDVL_->publish(std::move(dvlMsg));

        // Publish DVL as Odometry message for EKF
        nav_msgs::msg::Odometry dvlOdomMsg;
        dvlOdomMsg.header.stamp = tNow;
        dvlOdomMsg.header.frame_id = "dvl_link";
        dvlOdomMsg.child_frame_id = "base_link";
        dvlOdomMsg.twist.twist.linear.x = dvl_vx;
        dvlOdomMsg.twist.twist.linear.y = dvl_vy;
        dvlOdomMsg.twist.twist.linear.z = dvl_vz;
        dvlOdomMsg.twist.twist.angular.x = packet->wx * 0.1f;
        dvlOdomMsg.twist.twist.angular.y = packet->wy * 0.1f;
        dvlOdomMsg.twist.twist.angular.z = packet->wz * 0.1f;
        pubDVLOdom_->publish(std::move(dvlOdomMsg));

        // DVL altitude
        std_msgs::msg::Float32 dvl_alt_msg;
        dvl_alt_msg.data = static_cast<float>(packet->dvl_altitude) * 0.001f;
        pubDVLAltitude_->publish(dvl_alt_msg);

        // DVL status
        std_msgs::msg::UInt16 dvl_status_msg;
        dvl_status_msg.data = packet->dvl_status;
        pubDVLStatus_->publish(dvl_status_msg);

        // DR pose
        geometry_msgs::msg::PoseStamped dr_pose_msg;
        dr_pose_msg.header.stamp = tNow;
        dr_pose_msg.header.frame_id = "dvl_link";
        dr_pose_msg.pose.position.x = static_cast<float>(packet->dr_x_cm) * 0.01f; // cm to m
        dr_pose_msg.pose.position.y = static_cast<float>(packet->dr_y_cm) * 0.01f;
        dr_pose_msg.pose.position.z = static_cast<float>(packet->dr_z_cm) * 0.01f;
        // Convert centi-degrees to radians for orientation
        float roll_rad = static_cast<float>(packet->dr_roll_cdeg) * 0.01f * M_PI / 180.0f;
        float pitch_rad = static_cast<float>(packet->dr_pitch_cdeg) * 0.01f * M_PI / 180.0f;
        float yaw_rad = static_cast<float>(packet->dr_yaw_cdeg) * 0.01f * M_PI / 180.0f;
        // Approximate quaternion from Euler (yaw, pitch, roll)
        float cr = cos(roll_rad * 0.5);
        float sr = sin(roll_rad * 0.5);
        float cp = cos(pitch_rad * 0.5);
        float sp = sin(pitch_rad * 0.5);
        float cy = cos(yaw_rad * 0.5);
        float sy = sin(yaw_rad * 0.5);
        dr_pose_msg.pose.orientation.w = cr * cp * cy + sr * sp * sy;
        dr_pose_msg.pose.orientation.x = sr * cp * cy - cr * sp * sy;
        dr_pose_msg.pose.orientation.y = cr * sp * cy + sr * cp * sy;
        dr_pose_msg.pose.orientation.z = cr * cp * sy - sr * sp * cy;
        pubDRPose_->publish(dr_pose_msg);

        // Desired pitch
        std_msgs::msg::Float32 pitch_msg;
        pitch_msg.data = static_cast<float>(packet->desired_pitch_cmd) * 0.01f;
        pubDesiredPitch_->publish(pitch_msg);

        // PID status - publish on every packet for reliability
        {
            batman_msgs::msg::PIDStatus pid_status_msg;
            pid_status_msg.roll_enabled = (packet->pid_status & (1 << 0)) != 0;
            pid_status_msg.depth_enabled = (packet->pid_status & (1 << 1)) != 0;
            pid_status_msg.pitch_enabled = (packet->pid_status & (1 << 2)) != 0;
            pid_status_msg.yaw_enabled = (packet->pid_status & (1 << 3)) != 0;
            pid_status_pub_->publish(pid_status_msg);
            previous_pid_status_ = packet->pid_status;
        }
    }

    // ///////////////
    // UDP Msg Forward
    // ///////////////
    void BatmanInterfaceComponent::subServosInputCb(batman_msgs::msg::InPacket::SharedPtr &&msg)
    {
        std::lock_guard lck(msgMtx_);

        servoBuffer_[0] = 0x02; // Identifier
        std::size_t oft = 1;

        // Timestamp (ms)
        const uint64_t time_ns = now().nanoseconds();
        const uint32_t time_ms = static_cast<uint32_t>((time_ns - t0_) / 1000000U);
        memcpy(servoBuffer_.data() + oft, &time_ms, 4);
        oft += 4;

        // Servo Inputs (3 floats)
        float axis1 = msg ? msg->axis1 : 0.0f;
        float axis2 = msg ? msg->axis2 : 0.0f;
        float axis3 = msg ? msg->axis3 : 0.0f;

        memcpy(servoBuffer_.data() + oft, &axis1, 4);
        oft += 4;
        memcpy(servoBuffer_.data() + oft, &axis2, 4);
        oft += 4;
        memcpy(servoBuffer_.data() + oft, &axis3, 4);
        oft += 4;

        // Buttons mask
        uint16_t buttons = msg ? static_cast<uint16_t>(msg->buttons_mask) : latest_buttons_mask_;
        memcpy(servoBuffer_.data() + oft, &buttons, 2);
        oft += 2;

        // Sync
        const uint32_t sync = 0;
        memcpy(servoBuffer_.data() + oft, &sync, 4);

        const std::size_t send_size = oft + 4;
        if (!udp_)
        {
            RCLCPP_ERROR(this->get_logger(), "UDP server not initialized");
            return;
        }
        udp_->sendMsg(std::vector<uint8_t>(servoBuffer_.begin(), servoBuffer_.begin() + send_size));
    }

    void BatmanInterfaceComponent::depthCallback(const batman_msgs::msg::OutPacket::SharedPtr msg)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "world";
        marker.header.stamp = this->get_clock()->now();
        marker.ns = "depth_marker";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        marker.action = visualization_msgs::msg::Marker::ADD;

        marker.pose.position.x = 0.0;
        marker.pose.position.y = 0.0;
        marker.pose.position.z = 2.0;
        marker.scale.z = 0.2;

        marker.color.a = 1.0;
        marker.color.r = 1.0;
        marker.color.g = 1.0;
        marker.color.b = 1.0;

        float depth_m = 0.0f;
        float temp_c = 0.0f;
        if (msg)
        {
            depth_m = static_cast<float>(msg->depth) * 0.01f - depth_offset_;
            temp_c = static_cast<float>(msg->temperature) * 0.01f;
        }
        marker.text = "Depth: " + std::to_string(depth_m) + " m\nTemp: " + std::to_string(temp_c) + " C";
        marker_publisher_->publish(marker);
    }

    //////////////////
    // Joystick Callback (Direct Mode)
    //////////////////
    void BatmanInterfaceComponent::subJoystickCb(sensor_msgs::msg::Joy::SharedPtr &&msg)
    {
        if (!msg || msg->axes.size() < 4)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Joystick message has insufficient axes (expected at least 4)");
            return;
        }

        // Extract joystick axes: yaw(0), pitch(1), roll(3)
        yawAxis_ = msg->axes[0];
        pitchAxis_ = msg->axes[1];
        rollAxis_ = msg->axes[2];

        // Apply trims and build InPacket
        Batman::InPacket pkt;
        memset(&pkt, 0, sizeof(pkt));
        pkt.header = 0x02;

        // Calculate timestamp (milliseconds since node start)
        uint64_t now_ns = this->now().nanoseconds();
        uint32_t timestamp_ms = static_cast<uint32_t>((now_ns - t0_) / 1000000ULL);
        pkt.time = timestamp_ms;

        // Apply servo trims (InPacket uses floats for axes)
        pkt.axis1 = yawAxis_ + servoTrim1_;
        pkt.axis2 = pitchAxis_ + servoTrim2_;
        pkt.axis3 = rollAxis_ + servoTrim3_;

        // Extract button mask (first 8 buttons → bits 0..7)
        uint16_t button_mask = 0;
        for (size_t i = 0; i < std::min<size_t>(16, msg->buttons.size()); ++i)
        {
            if (msg->buttons[i])
            {
                button_mask |= (1 << i);
            }
        }
        pkt.buttons_mask = button_mask;

        // Update the latest button mask for other subscribers
        {
            std::lock_guard<std::mutex> lck(msgMtx_);
            latest_buttons_mask_ = button_mask;
        }

        // Publish the compact button mask so UI (FlighInfoDisplay / VehicleInformationWidget)
        // and any other subscribers can observe button presses originating from this joystick
        if (buttons_mask_pub_)
        {
            std_msgs::msg::UInt16 bm;
            bm.data = static_cast<uint16_t>(button_mask);
            buttons_mask_pub_->publish(bm);
        }

        // Sync field (InPacket doesn't have checksum, just sync)
        pkt.sync = 0;

        // Send via UDP
        if (udp_)
        {
            std::vector<uint8_t> buffer(sizeof(pkt));
            memcpy(buffer.data(), &pkt, sizeof(pkt));
            udp_->sendMsg(buffer);
        }
        else
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                  "UDP server not initialized, cannot send joystick data");
        }
    }

    //////////////////
    // Trim Update Timer Callback
    //////////////////
    void BatmanInterfaceComponent::trimUpdateTimerCb()
    {
        // Get current parameter values
        servoTrim1_ = this->get_parameter("servoTrim1").as_double();
        servoTrim2_ = this->get_parameter("servoTrim2").as_double();
        servoTrim3_ = this->get_parameter("servoTrim3").as_double();
        servoTrim4_ = this->get_parameter("servoTrim4").as_double();

        // Detect and log changes
        bool changed = false;
        if (std::abs(servoTrim1_ - lastServoTrim1_) > 1e-6)
        {
            RCLCPP_INFO(this->get_logger(), "servoTrim1 updated: %.3f -> %.3f", lastServoTrim1_, servoTrim1_);
            lastServoTrim1_ = servoTrim1_;
            changed = true;
        }
        if (std::abs(servoTrim2_ - lastServoTrim2_) > 1e-6)
        {
            RCLCPP_INFO(this->get_logger(), "servoTrim2 updated: %.3f -> %.3f", lastServoTrim2_, servoTrim2_);
            lastServoTrim2_ = servoTrim2_;
            changed = true;
        }
        if (std::abs(servoTrim3_ - lastServoTrim3_) > 1e-6)
        {
            RCLCPP_INFO(this->get_logger(), "servoTrim3 updated: %.3f -> %.3f", lastServoTrim3_, servoTrim3_);
            lastServoTrim3_ = servoTrim3_;
            changed = true;
        }
        if (std::abs(servoTrim4_ - lastServoTrim4_) > 1e-6)
        {
            RCLCPP_INFO(this->get_logger(), "servoTrim4 updated: %.3f -> %.3f", lastServoTrim4_, servoTrim4_);
            lastServoTrim4_ = servoTrim4_;
            changed = true;
        }

        if (changed)
        {
            RCLCPP_INFO(this->get_logger(), "New servo trims: [%.3f, %.3f, %.3f, %.3f]",
                        servoTrim1_, servoTrim2_, servoTrim3_, servoTrim4_);
        }
    }

    //////////////////
    // Calculate CRC16-CCITT
    //////////////////
    uint16_t BatmanInterfaceComponent::calculateChecksum(const uint8_t *data, size_t length)
    {
        static const uint16_t crc16_table[256] = {
            0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7,
            0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF,
            0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6,
            0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE,
            0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485,
            0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D,
            0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4,
            0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC,
            0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823,
            0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B,
            0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12,
            0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
            0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41,
            0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49,
            0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70,
            0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78,
            0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F,
            0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067,
            0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E,
            0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256,
            0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D,
            0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405,
            0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C,
            0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634,
            0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB,
            0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3,
            0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A,
            0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92,
            0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9,
            0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1,
            0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8,
            0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0};

        uint16_t crc = 0xFFFF;

        for (size_t i = 0; i < length; i++)
        {
            crc = (crc << 8) ^ crc16_table[(crc >> 8) ^ data[i]];
        }

        return crc;
    }

} // namespace batman

RCLCPP_COMPONENTS_REGISTER_NODE(batman::BatmanInterfaceComponent)
