#ifndef __NETWORK_MANAGER_H_INCLUDED__
#define __NETWORK_MANAGER_H_INCLUDED__

#include "config.h"
#include "batman/packet.h"
#include "devices/Imu.h"
#include "devices/DepthSensor.h"
#include "devices/Dvl.h"
#include <AsyncUDP_Teensy41.hpp>
#include <functional>

namespace Batman
{

    class NetworkManager
    {
    public:
        NetworkManager();
        bool init();
        void update();
        void onPacketReceived(std::function<void(const InPacket &)> callback);
        // Callbacks for non-joystick packets
        void onPIDReceived(std::function<void(const PIDPacket &)> callback);
        void onSetpointReceived(std::function<void(uint8_t, float)> callback);

        void sendState(const OutPacket &packet);
        // High-level telemetry sender: NetworkManager performs serialization
        // Send telemetry. desired_pitch is the actuator pitch output (normalized -1..1)
        void sendTelemetry(const ImuData &imu, const DepthData &depth,
                           uint16_t ping_distance_mm, uint8_t ping_confidence,
                           uint8_t leak_flag, const DvlData &dvl = DvlData(), float desired_pitch = 0.0f, uint8_t pid_status = 0);

        void connect();
        bool isConnected() const;

    private:
        AsyncUDP _udp_receive;
        AsyncUDP _udp_send;

        // Reusable transmit packet to avoid stack allocations each send
        OutPacket _tx_pkt;

        unsigned long _last_retry_time = 0;

        std::function<void(const InPacket &)> _packet_callback;
        std::function<void(const PIDPacket &)> _pid_callback;
        std::function<void(uint8_t, float)> _setpoint_callback;
        void parsePacket(AsyncUDPPacket &packet);

        IPAddress _remote_ip; // IP to send telemetry back to

        enum class State
        {
            DISCONNECTED,
            CONNECTING_DHCP,
            CONNECTING_STATIC,
            CONNECTED
        };
        State _state;
        uint32_t _dhcp_start_time;

        void configureUdp();
    };

} // namespace Batman
#endif