#include "batman/VehicleManager.h"
#include "batman/Logger.h"
#include <Arduino.h> // TODO: benchmark overhead caused by this
#include <cmath>
#include <cstring>
#include <iostream>

namespace Batman
{

    // Runtime toggle for blocking diagnostics. Set to true to enable timing logs
    // without needing to recompile. Can be turned off at runtime if desired.
    static bool MEASURE_BLOCKING_RUNTIME = false;

    VehicleManager::VehicleManager() : _status(Status::INIT),
                                       _network(),
                                       _actuators(),
                                       _imu(Wire1, MYAHRS_I2C_ADDRESS),
                                       _depth_sensor(Wire),
                                       _ping_sensor(Serial2),
                                       _dvl(Serial8, DVL_SERIAL_BAUD),
                                       _ping_ready(false),
                                       _last_ping_retry(0),
                                       _latest_joystick_input({0, 0, 0})
    {
    }

    // (Serialization and CRC moved to NetworkManager::sendTelemetry)

    void VehicleManager::init()
    {
        Serial.begin(115200);
        while (!Serial && millis() < 4000)
            ;

        LOG_INFO_MOD(Module::GLOBAL, "\n===== Batman ROV Booting Up =====");

        // ---- Hardware peripherals ----
        Wire.begin();
        Wire1.begin();
        // Serial1.begin(9600);
        Serial2.begin(9600);
        pinMode(LEAK_PIN, INPUT);
        pinMode(BUILTIN_LED_PIN, OUTPUT);
        digitalWrite(BUILTIN_LED_PIN, LOW);

        _network.init();
        _actuators.init();

        _network.onPacketReceived([this](const InPacket &packet)
                                  { this->onPacketReceived(packet); });

        // Handle incoming PID tuning packets from ROS (forwarded via UDP)
        _network.onPIDReceived([this](const Batman::PIDPacket &pkt)
                               {
                                   // Forward the parsed PID packet to ActuatorManager
                                   _actuators.applyPIDPacket(pkt); });

        // Handle simple setpoint packets (id + float)
        // All setpoint handling (including enabling/disabling controllers)
        // is centralized in ActuatorManager. Forward raw setpoints there so
        // the ActuatorManager remains the single source of truth for PID
        // activation flags and setpoints.
        _network.onSetpointReceived([this](uint8_t id, float value)
                                    { _actuators.applySetpoint(id, value); });

        bool imu_ok = _imu.init();
        bool depth_ok = _depth_sensor.init();
        bool ping_ok = _ping_sensor.initialize();
        bool dvl_ok = _dvl.init();

        if (!imu_ok)
            LOG_WARN_MOD(Module::GLOBAL, "! IMU not ready at boot.");
        if (!depth_ok)
            LOG_WARN_MOD(Module::GLOBAL, "! Depth sensor not ready at boot.");
        if (!ping_ok)
            LOG_WARN_MOD(Module::GLOBAL, "! Ping sensor not ready at boot.");
        if (!dvl_ok)
            LOG_WARN_MOD(Module::GLOBAL, "! DVL not ready at boot.");

        _ping_ready = ping_ok;
        Serial.println("Batman VehicleManager initialized.");
        Serial.print("IMU status: ");
        Serial.println(imu_ok ? "OK" : "FAIL");
        Serial.print("Depth sensor status: ");
        Serial.println(depth_ok ? "OK" : "FAIL");
        Serial.print("Ping sensor status: ");
        Serial.println(ping_ok ? "OK" : "FAIL");
        Serial.print("DVL status: ");
        Serial.println(dvl_ok ? "OK" : "FAIL");

        // ---- Network connect (DHCP may take time) ----
        _network.connect();

        _status = Status::INIT;
        last_blink_time = millis();

        LOG_INFO_MOD(Module::GLOBAL, "VehicleManager init complete. Entering INIT state.");
    }

    void VehicleManager::update()
    {
        uint32_t update_start = micros();
        _network.update();
        static uint32_t last_retry_time = 0;
        uint32_t current_time = millis();

        // Copy latest joystick input atomically to avoid race conditions
        JoystickInput joystick = _latest_joystick_input;

        switch (_status)
        {
        case Status::INIT:
            _actuators.setNeutral();
            if (current_time - last_retry_time > 2000)
            {
                last_retry_time = current_time;

                bool imu_ok = _imu.init();
                bool depth_ok = _depth_sensor.init();
                _ping_sensor.initialize(); // Ping sensor init result not used in INIT state
                bool dvl_ok = _dvl.init();

                if (!_network.isConnected())
                {
                    _network.connect();
                }

                if (imu_ok && depth_ok && dvl_ok && _network.isConnected())
                {
                    _status = Status::RUNNING;
                    LOG_INFO_MOD(Module::GLOBAL, "Sensors and network are ok. RUNNING state.");
                    // Reset sensor poll timers to avoid immediate slow polls after entering RUNNING
                    _last_slow_poll_ms = millis();
                    _last_dvl_poll_ms = millis();
                }
                else
                {
                    if (!imu_ok)
                        LOG_WARN_MOD(Module::GLOBAL, "INIT: Waiting for IMU...");
                    if (!depth_ok)
                        LOG_WARN_MOD(Module::GLOBAL, "INIT: Waiting for Depth Sensor...");
                    if (!dvl_ok)
                        LOG_WARN_MOD(Module::GLOBAL, "INIT: Waiting for DVL...");
                    if (!_network.isConnected())
                        LOG_WARN_MOD(Module::GLOBAL, "INIT: Waiting for Network...");
                }
            }
            break;

        case Status::RUNNING:
        {
            if (!_network.isConnected())
            {
                LOG_ERROR_MOD(Module::GLOBAL, "Network connection lost! Entering FAILURE state.");
                _status = Status::FAILURE;
                _actuators.setNeutral();
                last_retry_time = 0;
                return;
            }

            // Get current time once for all timing checks
            const uint32_t now_ms = millis();

            // === FAST SENSORS: IMU + leak (non-blocking) ===
            readFastSensors();

            // === FAST POLL SENSORS: depth at 10 Hz (optimal balance) ===
            const uint32_t FAST_POLL_INTERVAL_MS = 100; // 10 Hz for depth (optimal performance)
            if (now_ms - _last_fast_poll_ms >= FAST_POLL_INTERVAL_MS)
            {
                _last_fast_poll_ms = now_ms;

                // Depth read (moved from slow poll for max speed testing)
                uint32_t _depth_start = 0;
                if (MEASURE_BLOCKING_RUNTIME)
                    _depth_start = micros();
                _depth_sensor.read(_depth_data);
                if (MEASURE_BLOCKING_RUNTIME)
                {
                    uint32_t _depth_dt = micros() - _depth_start;
                    if (_depth_dt > 10000) // Log all depth reads > 10ms
                    {
                        LOG_WARN_F(Module::GLOBAL, "depth.read() blocking time: %lu us", _depth_dt);
                    }
                }

                // Update packet with latest depth
                _current_state_packet.depth = _depth_data.depth;
                _current_state_packet.temperature = _depth_data.temperature;
            }

            // Run actuators/update with up-to-date IMU and the last-known (possibly stale) depth
            _actuators.update(
                joystick,
                _imu_data,
                _depth_data,
                _actuators._depthPIDEnabled,
                _actuators.getDepthSetpoint(),
                1.0f,
                _actuators._rollPIDEnabled); // roll PID enabled state forwarded

            // === SLOW SENSORS: poll blocking devices on a timer (e.g. depth/ping) ===
            const uint32_t SLOW_POLL_INTERVAL_MS = 500; // 2 Hz (depth and ping)
            if (now_ms - _last_slow_poll_ms >= SLOW_POLL_INTERVAL_MS)
            {
                _last_slow_poll_ms = now_ms;

                // Ping sensor update (slow)
                if (_ping_ready)
                {
                    uint32_t _ping_start = 0;
                    if (MEASURE_BLOCKING_RUNTIME)
                        _ping_start = micros();

                    if (_ping_sensor.update())
                    {
                        float ping_mm = static_cast<float>(_ping_sensor.distance());
                        // LOG_DEBUG_F(Module::GLOBAL, "Raw ping distance: %.2f mm", ping_mm);
                        if (ping_mm < 0)
                            ping_mm = 0;
                        if (ping_mm > UINT16_MAX)
                            ping_mm = UINT16_MAX;
                        _current_state_packet.ping_distance_mm = static_cast<uint16_t>(ping_mm);
                        _current_state_packet.ping_confidence = static_cast<uint8_t>(_ping_sensor.confidence());
                    }

                    if (MEASURE_BLOCKING_RUNTIME)
                    {
                        uint32_t _ping_dt = micros() - _ping_start;
                        if (_ping_dt > 2000)
                        {
                            LOG_WARN_F(Module::GLOBAL, "ping.update() blocking time: %lu us", _ping_dt);
                        }
                    }
                }
            }

            // === FAST SENSORS: DVL (non-blocking, higher frequency) ===
            const uint32_t DVL_POLL_INTERVAL_MS = 66; // 15 Hz for DVL
            if (now_ms - _last_dvl_poll_ms >= DVL_POLL_INTERVAL_MS)
            {
                _last_dvl_poll_ms = now_ms;

                // DVL update (non-blocking update + optional read)
                uint32_t _dvl_start = 0;
                if (MEASURE_BLOCKING_RUNTIME)
                    _dvl_start = micros();
                bool dvl_updated = _dvl.update();
                if (dvl_updated)
                    _dvl.read(_dvl_data);
                if (MEASURE_BLOCKING_RUNTIME)
                {
                    uint32_t _dvl_dt = micros() - _dvl_start;
                    if (_dvl_dt > 2000)
                    {
                        LOG_WARN_F(Module::GLOBAL, "dvl.update() blocking time: %lu us", _dvl_dt);
                    }
                }

                // Debug print DVL data
                if (_dvl_data.velocity_available)
                {
                    // LOG_DEBUG_F(Module::GLOBAL, "DVL: vx=%.3f vy=%.3f vz=%.3f valid=%c alt=%.3f fom=%.3f time=%.1f status=%d",
                    //             _dvl_data.vx, _dvl_data.vy, _dvl_data.vz, _dvl_data.valid, _dvl_data.altitude, _dvl_data.fom, _dvl_data.time, _dvl_data.status);
                }
                else if (dvl_updated)
                {
                    LOG_INFO_MOD(Module::GLOBAL, "DVL updated but no velocity data available");
                }
                if (_dvl_data.dead_reckoning_available)
                {
                    // LOG_DEBUG_F(Module::GLOBAL, "DVL DR: x=%.3f y=%.3f z=%.3f roll=%.1f pitch=%.1f yaw=%.1f std=%.3f status=%d",
                    //             _dvl_data.dr_x, _dvl_data.dr_y, _dvl_data.dr_z, _dvl_data.dr_roll, _dvl_data.dr_pitch, _dvl_data.dr_yaw, _dvl_data.dr_std, _dvl_data.dr_status);
                }
            }

            // Telemetry measurement (keep measurement around sendTelemetry call)
            uint32_t _telemetry_start = 0;
            if (MEASURE_BLOCKING_RUNTIME)
                _telemetry_start = micros();

            if (_network.isConnected())
            {
                uint8_t pid_status = 0;
                if (_actuators._rollPIDEnabled)
                    pid_status |= (1 << 0);
                if (_actuators._depthPIDEnabled)
                    pid_status |= (1 << 1);
                if (_actuators._pitchPIDEnabled)
                    pid_status |= (1 << 2);
                if (_actuators._yawPIDEnabled)
                    pid_status |= (1 << 3);

                _network.sendTelemetry(_imu_data, _depth_data,
                                       static_cast<uint16_t>(_current_state_packet.ping_distance_mm),
                                       static_cast<uint8_t>(_current_state_packet.ping_confidence),
                                       static_cast<uint8_t>(_current_state_packet.leak),
                                       _dvl_data,
                                       static_cast<float>(_actuators.getDesiredPitchAngle()),
                                       pid_status);
            }
            // Serial.println(" Sent Telemetry ");
            // Serial.println(_current_state_packet.ping_distance_mm);
            // Serial.println(_current_state_packet.ping_confidence);

            if (MEASURE_BLOCKING_RUNTIME)
            {
                uint32_t _telemetry_dt = micros() - _telemetry_start;
                if (_telemetry_dt > 2000)
                {
                    LOG_WARN_F(Module::GLOBAL, "sendTelemetry blocking time: %lu us", _telemetry_dt);
                }
            }

            // printDebugInfo();

            break;
        }

        case Status::FAILURE:
        {
            _actuators.setNeutral();

            if (current_time - last_blink_time > 500)
            {
                digitalWrite(BUILTIN_LED_PIN, !digitalRead(BUILTIN_LED_PIN));
                last_blink_time = current_time; // blink faster in FAILURE
            }
            // Try to recover sensors periodically
            if (current_time - last_retry_time > 5000)
            {
                last_retry_time = current_time;

                bool imu_ok = _imu.init();
                bool depth_ok = _depth_sensor.init();
                _ping_sensor.initialize(); // Ping sensor init result not used in FAILURE state

                if (!_network.isConnected())
                {
                    _network.connect();
                }

                if (imu_ok && depth_ok && _network.isConnected())
                {
                    LOG_INFO_MOD(Module::GLOBAL, "Recovery successful. Switching back to RUNNING.");
                    _status = Status::RUNNING;
                    // Reset sensor poll timers to avoid immediate slow polls after recovery
                    _last_slow_poll_ms = millis();
                    _last_dvl_poll_ms = millis();
                }
            }
            break;
        }
        }
        static uint32_t loop_counter = 0;
        static uint32_t last_freq_time = 0;

        loop_counter++;
        uint32_t now = micros();

        // Print frequency every 1 second
        if (now - last_freq_time >= 1000000) // 1,000,000 microseconds = 1 second
        {
            // Use LOG_INFO_F which is already part of your Logger
            // LOG_DEBUG_F(Module::GLOBAL, "Loop Frequency: %lu Hz", loop_counter);

            // Reset for next second
            loop_counter = 0;
            last_freq_time = now;
        }

        uint32_t update_end = micros();
        uint32_t update_duration = update_end - update_start;
        if (update_duration > 300000) // Log if update takes more than 300ms (increased to eliminate expected slow poll warnings)
        {
            LOG_WARN_F(Module::GLOBAL, "Slow update: %lu us", update_duration);
        }
    }

    void VehicleManager::onPacketReceived(const InPacket &packet)
    {
        _latest_joystick_input.roll = packet.axis3;
        _latest_joystick_input.pitch = packet.axis2;
        _latest_joystick_input.yaw = packet.axis1;
        _latest_joystick_input.buttons_mask = packet.buttons_mask;
    }

    void VehicleManager::readFastSensors()
    {
        // Read only the non-blocking, high-rate sensors here so the control loop
        // remains responsive. Depth is now polled on the fast timer. Ping/DVL are polled on slow timers.
        if (!_imu.read(_imu_data))
        {
            // IMU read failed - zero the imu_data to keep consistent state
            std::memset(&_imu_data, 0, sizeof(_imu_data));
        }

        // Read leak sensor (very cheap, digital)
        _current_state_packet.leak = static_cast<uint8_t>(digitalRead(LEAK_PIN));
    }

    void VehicleManager::printDebugInfo()
    {
        static uint32_t last_print_time = 0;
        uint32_t current_time = millis();

        if (current_time - last_print_time > 1000)
        {
            if (static_cast<uint8_t>(LogLevel::DEBUG) <= static_cast<uint8_t>(moduleLevels[static_cast<uint8_t>(Module::GLOBAL)].level))
            {
                LOG_DEBUG_MOD(Module::GLOBAL, "Vehicle State:");
                Serial.print("  Depth: ");
                Serial.print(_current_state_packet.depth);
                Serial.print(" m, Temp: ");
                Serial.print(_current_state_packet.temperature);
                Serial.print(" C, Ping: ");
                Serial.print(_current_state_packet.ping_distance_mm);
                Serial.println(" mm");
            }
            last_print_time = current_time;
        }
    }

} // namespace Batman
