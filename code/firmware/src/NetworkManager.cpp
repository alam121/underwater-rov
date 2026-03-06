#include "batman/NetworkManager.h"
#include "batman/Logger.h"
#include <cstdint>
#include <cmath>
#include <cstring>

// CRC lookup table for CRC-16-CCITT
static uint16_t crc_table[256];

// Function to initialize the CRC lookup table
static void init_crc16_ccitt_table()
{
    for (uint16_t i = 0; i < 256; i++)
    {
        uint16_t crc = i << 8;
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x1021;
            else
                crc <<= 1;
        }
        crc_table[i] = crc;
    }
}

// Function to calculate CRC using the lookup table
static uint16_t calculate_crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++)
    {
        crc = (crc << 8) ^ crc_table[(crc >> 8) ^ data[i]];
    }
    return crc;
}

namespace Batman
{

    NetworkManager::NetworkManager() : _packet_callback(nullptr),
                                       _state(State::DISCONNECTED),
                                       _dhcp_start_time(0)
    {
        init_crc16_ccitt_table();
    }

    bool NetworkManager::init()
    {
        LOG_INFO_MOD(Module::NETWORK, "Initializing NetworkManager...");
        return true;
    }

    void NetworkManager::connect()
    {
        // Only try to connect if we are fully disconnected.
        if (_state != State::DISCONNECTED)
        {
            return;
        }

        LOG_INFO_MOD(Module::NETWORK, "Starting network connection attempt...");

        if (USE_DHCP)
        {
            Ethernet.begin(MAC_ADDRESS);
            _state = State::CONNECTING_DHCP;
            _dhcp_start_time = millis();
        }
        else
        {
            Ethernet.begin(STATIC_IP, SUBNET, GATEWAY, DNS_SERVER);
            _state = State::CONNECTING_STATIC;
        }
    }

    void NetworkManager::update()
    {
        unsigned long now = millis();

        switch (_state)
        {
        case State::DISCONNECTED:
            // Do nothing. Waiting for VehicleManager to call connect().
            break;

        case State::CONNECTING_DHCP:
            if (Ethernet.localIP())
            {
                LOG_INFO_MOD(Module::NETWORK, "DHCP lease acquired.");
                configureUdp();
                _state = State::CONNECTED;
            }
            else if (now - _dhcp_start_time > 1000) // 1 second timeout
            {
                LOG_WARN_MOD(Module::NETWORK, "DHCP timed out. Falling back to static IP.");
                Ethernet.begin(STATIC_IP, SUBNET, GATEWAY, DNS_SERVER);
                _state = State::CONNECTING_STATIC;
            }
            break;

        case State::CONNECTING_STATIC:
            if (Ethernet.localIP())
            {
                LOG_INFO_MOD(Module::NETWORK, "Static IP configured.");
                configureUdp();
                _state = State::CONNECTED;
            }
            break;

        case State::CONNECTED:
            if (Ethernet.linkStatus() != EthernetLinkStatus::LinkON)
            {
                LOG_ERROR_MOD(Module::NETWORK, "! Ethernet link lost.");
                _state = State::DISCONNECTED;
            }
            break;
        }
    }

    void NetworkManager::configureUdp()
    {
        LOG_INFO_MOD(Module::NETWORK, "  IP Address: ");
        LOG_DEBUG_IP(Module::NETWORK, Ethernet.localIP());

        if (_udp_receive.listen(RECEIVE_PORT))
        {
            _udp_receive.onPacket([this](AsyncUDPPacket &packet)
                                  { this->parsePacket(packet); });
            LOG_INFO_MOD(Module::NETWORK, "  UDP receiver listening.");
        }
        else
        {
            LOG_ERROR_MOD(Module::NETWORK, "! FAILED to listen for UDP packets.");
            _state = State::DISCONNECTED; // Connection failed
            return;
        }

        // _udp_send.connect(DESTINATION_IP, SEND_PORT); // Removed: will send to dynamic IP
        LOG_INFO_MOD(Module::NETWORK, "  NetworkManager is now operational.");
    }

    bool NetworkManager::isConnected() const
    {
        return _state == State::CONNECTED;
    }

    void NetworkManager::onPacketReceived(std::function<void(const InPacket &)> callback)
    {
        _packet_callback = callback;
    }

    void NetworkManager::onPIDReceived(std::function<void(const PIDPacket &)> callback)
    {
        _pid_callback = callback;
    }

    void NetworkManager::onSetpointReceived(std::function<void(uint8_t, float)> callback)
    {
        _setpoint_callback = callback;
    }

    void NetworkManager::parsePacket(AsyncUDPPacket &packet)
    {
        // Log source of packet
        IPAddress remote_ip = packet.remoteIP();
        uint16_t remote_port = packet.remotePort();
        (void)remote_ip; // Silence unused-variable warnings when logging is disabled
        (void)remote_port;

        // Store the remote IP to send telemetry back to
        _remote_ip = remote_ip;

        const size_t len = packet.length();
        const uint8_t *data = packet.data();

        if (len == sizeof(Batman::InPacket))
        {
            const Batman::InPacket *in_packet = reinterpret_cast<const Batman::InPacket *>(data);
            // Call registered callback if present
            if (_packet_callback)
            {
                _packet_callback(*in_packet);
            }
            else
            {
                LOG_WARN_MOD(Module::NETWORK, "No packet callback registered.");
            }

            return;
        }

        // PID tuning packet
        if (len == sizeof(Batman::PIDPacket))
        {
            Batman::PIDPacket pkt;
            std::memcpy(&pkt, data, sizeof(pkt));
            // Log the id and P value for quick debug
            char dbg[64];
            snprintf(dbg, sizeof(dbg), "PID packet id=0x%02X P=%.6f", pkt.id, pkt.p);
            LOG_INFO_MOD(Module::NETWORK, dbg);
            if (_pid_callback)
            {
                _pid_callback(pkt);
            }
            return;
        }

        // Simple setpoint: id (1) + float (4)
        if (len == 1 + sizeof(float))
        {
            uint8_t id = data[0];

            // Decode float from bytes explicitly to avoid any platform/endianness
            // surprises. ROS / x86 will send IEEE754 little-endian floats; Teensy
            // (ARM) is also little-endian but assembling bytes explicitly makes
            // the intent obvious and easier to debug.
            float value = 0.0f;
            if (sizeof(float) == 4)
            {
                uint32_t u = (uint32_t)data[1] | ((uint32_t)data[2] << 8) | ((uint32_t)data[3] << 16) | ((uint32_t)data[4] << 24);
                std::memcpy(&value, &u, sizeof(float));
            }
            else
            {
                // Fallback: conservative memcpy if float size is unexpected
                std::memcpy(&value, data + 1, sizeof(float));
            }

            // Log raw bytes and interpreted value to help debug mismatches
            char dbg[128];
            snprintf(dbg, sizeof(dbg), "Setpoint packet id=0x%02X raw=%02X %02X %02X %02X val=%.6f",
                     id, data[1], data[2], data[3], data[4], value);
            // LOG_INFO_MOD(Module::NETWORK, dbg);

            if (_setpoint_callback)
            {
                _setpoint_callback(id, value);
            }
            return;
        }

        // Unknown packet size — keep previous behavior: log and hex-dump head
        {
            char log_buffer[96];
            snprintf(log_buffer, sizeof(log_buffer),
                     "WARN: Dropped packet of size %zu, expected %zu.",
                     len, sizeof(Batman::InPacket));
            LOG_WARN_MOD(Module::NETWORK, log_buffer);
            // Dump first bytes to help debugging
            size_t dbg_len = std::min<size_t>(len, 16);
            Serial.print("data (hex): ");
            for (size_t i = 0; i < dbg_len; ++i)
            {
                if (data[i] < 0x10)
                    Serial.print('0');
                Serial.print(data[i], HEX);
                Serial.print(' ');
            }
            Serial.println();
            return;
        }
    }

    void NetworkManager::sendTelemetry(const ImuData &imu, const DepthData &depth,
                                       uint16_t ping_distance_mm, uint8_t ping_confidence,
                                       uint8_t leak_flag, const DvlData &dvl, float desired_pitch, uint8_t pid_status)
    {
        if (_state != State::CONNECTED)
            return;
        std::memset(&_tx_pkt, 0, sizeof(_tx_pkt));
        _tx_pkt.header = 0xAA;
        _tx_pkt.version = 0x01;

        // Optimized rounding functions for common scales
        auto round_x1000 = [](float v) -> long { // For accelerometer (mg) and velocities (mm/s)
            float s = v * 1000.0f;
            return (s >= 0.0f) ? static_cast<long>(s + 0.5f) : static_cast<long>(s - 0.5f);
        };

        auto round_x100 = [](float v) -> long { // For depth (cm), temperature (centi-deg), DVL positions
            float s = v * 100.0f;
            return (s >= 0.0f) ? static_cast<long>(s + 0.5f) : static_cast<long>(s - 0.5f);
        };

        auto round_x10 = [](float v) -> long { // For gyro (deci-deg/sec)
            float s = v * 10.0f;
            return (s >= 0.0f) ? static_cast<long>(s + 0.5f) : static_cast<long>(s - 0.5f);
        };

        auto clamp_s16 = [](long v) constexpr -> int16_t
        {
            return (v > INT16_MAX) ? INT16_MAX : (v < INT16_MIN) ? INT16_MIN
                                                                 : static_cast<int16_t>(v);
        };

        // Accelerometer data (mg)
        _tx_pkt.ax = clamp_s16(round_x1000(imu.acc_x));
        _tx_pkt.ay = clamp_s16(round_x1000(imu.acc_y));
        _tx_pkt.az = clamp_s16(round_x1000(imu.acc_z));

        // Gyroscope data (deci-deg/sec)
        _tx_pkt.wx = clamp_s16(round_x10(imu.gyro_x));
        _tx_pkt.wy = clamp_s16(round_x10(imu.gyro_y));
        _tx_pkt.wz = clamp_s16(round_x10(imu.gyro_z));

        // Quaternion data (x10000)
        _tx_pkt.q1 = clamp_s16(static_cast<long>(imu.quat_x * 10000.0f + (imu.quat_x >= 0 ? 0.5f : -0.5f)));
        _tx_pkt.q2 = clamp_s16(static_cast<long>(imu.quat_y * 10000.0f + (imu.quat_y >= 0 ? 0.5f : -0.5f)));
        _tx_pkt.q3 = clamp_s16(static_cast<long>(imu.quat_z * 10000.0f + (imu.quat_z >= 0 ? 0.5f : -0.5f)));
        _tx_pkt.q4 = clamp_s16(static_cast<long>(imu.quat_w * 10000.0f + (imu.quat_w >= 0 ? 0.5f : -0.5f)));

        // Depth and temperature (centi-units)
        _tx_pkt.depth = clamp_s16(round_x100(depth.depth));
        _tx_pkt.temperature = clamp_s16(round_x100(depth.temperature));

        _tx_pkt.ping_distance_mm = ping_distance_mm;
        _tx_pkt.ping_confidence = ping_confidence;
        _tx_pkt.leak = leak_flag;

        if (dvl.velocity_available)
        {
            // DVL velocities (mm/s) and altitude/fom (mm)
            _tx_pkt.dvl_vx_mmps = static_cast<int32_t>(round_x1000(dvl.vx));
            _tx_pkt.dvl_vy_mmps = static_cast<int32_t>(round_x1000(dvl.vy));
            _tx_pkt.dvl_vz_mmps = static_cast<int32_t>(round_x1000(dvl.vz));
            _tx_pkt.dvl_altitude = static_cast<uint16_t>(round_x1000(dvl.altitude));
            _tx_pkt.dvl_fom = static_cast<uint16_t>(round_x1000(dvl.fom));

            // DVL status and timing
            _tx_pkt.dvl_valid = (dvl.valid == 'y') ? 1 : 0;
            _tx_pkt.dvl_status = dvl.status;
            _tx_pkt.dvl_time_ms = static_cast<uint32_t>(dvl.time_of_validity / 1000ULL);

            // Dead reckoning data (cm and centi-degrees)
            _tx_pkt.dr_x_cm = clamp_s16(round_x100(dvl.dr_x));
            _tx_pkt.dr_y_cm = clamp_s16(round_x100(dvl.dr_y));
            _tx_pkt.dr_z_cm = clamp_s16(round_x100(dvl.dr_z));
            _tx_pkt.dr_roll_cdeg = clamp_s16(round_x100(dvl.dr_roll));
            _tx_pkt.dr_pitch_cdeg = clamp_s16(round_x100(dvl.dr_pitch));
            _tx_pkt.dr_yaw_cdeg = clamp_s16(round_x100(dvl.dr_yaw));
            _tx_pkt.dr_time_ms = static_cast<uint32_t>(dvl.dr_ts * 1000.0f);
        }
        else
        {
            // Zero out DVL data when not available
            _tx_pkt.dvl_vx_mmps = 0;
            _tx_pkt.dvl_vy_mmps = 0;
            _tx_pkt.dvl_vz_mmps = 0;
            _tx_pkt.dvl_altitude = 0;
            _tx_pkt.dvl_fom = 0;
            _tx_pkt.dvl_valid = 0;
            _tx_pkt.dvl_status = 0;
            _tx_pkt.dvl_time_ms = 0;
            _tx_pkt.dr_x_cm = 0;
            _tx_pkt.dr_y_cm = 0;
            _tx_pkt.dr_z_cm = 0;
            _tx_pkt.dr_roll_cdeg = 0;
            _tx_pkt.dr_pitch_cdeg = 0;
            _tx_pkt.dr_yaw_cdeg = 0;
            _tx_pkt.dr_time_ms = 0;
        }

        // Desired pitch command (centi-degrees for 0.01 deg resolution)
        _tx_pkt.desired_pitch_cmd = clamp_s16(round_x100(desired_pitch));

        _tx_pkt.pid_status = pid_status;

        const size_t checksum_offset = sizeof(_tx_pkt) - sizeof(_tx_pkt.checksum);
        _tx_pkt.checksum = calculate_crc16_ccitt(reinterpret_cast<const uint8_t *>(&_tx_pkt), checksum_offset);

        _udp_send.writeTo(reinterpret_cast<const uint8_t *>(&_tx_pkt), sizeof(Batman::OutPacket), _remote_ip, SEND_PORT);
    }

    void NetworkManager::sendState(const OutPacket &packet)
    {
        if (_state != State::CONNECTED)
        {
            return;
        }
        static_assert(sizeof(Batman::OutPacket) <= 65535, "OutPacket too large");
        _udp_send.writeTo(reinterpret_cast<const uint8_t *>(&packet), sizeof(Batman::OutPacket), _remote_ip, SEND_PORT);
    }

} // namespace Batman
