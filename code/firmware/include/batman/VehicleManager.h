#ifndef __BATMAN_H_INCLUDED__
#define __BATMAN_H_INCLUDED__

#include "config.h"
#include "batman/packet.h"
#include "NetworkManager.h"
#include "ActuatorManager.h"
#include "devices/Imu.h"
#include "devices/DepthSensor.h"
#include "devices/Dvl.h"
#include "ping1d.h" // TODO: wrap this in a class

namespace Batman
{

    class VehicleManager
    {
    public:
        VehicleManager();
        void init();
        void update();

    private:
        enum class Status
        {
            INIT,
            RUNNING,
            FAILURE
        };

        Status _status;
        NetworkManager _network;
        ActuatorManager _actuators;

        Imu _imu;
        ImuData _imu_data;
        DepthSensor _depth_sensor;
        DepthData _depth_data;

        float _target_depth = 0.0f;

        // ping sensor
        Ping1D _ping_sensor;
        unsigned long _last_ping_retry = 0;
        bool _ping_ready = false;

        // DVL device
        Dvl _dvl;
        DvlData _dvl_data;

        JoystickInput _latest_joystick_input;
        OutPacket _current_state_packet;
        uint32_t last_blink_time;
        uint32_t current_time;

        // Sensor poll timers
        uint32_t _last_slow_poll_ms = 0;
        uint32_t _last_dvl_poll_ms = 0;
        uint32_t _last_fast_poll_ms = 0;

        void onPacketReceived(const InPacket &packet);
        void readFastSensors();
        void printDebugInfo();

    };

} // namespace Batman
#endif