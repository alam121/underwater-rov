#ifndef __DVL_H_INCLUDED__
#define __DVL_H_INCLUDED__

#include <Arduino.h>
#include "batman/config.h"

namespace Batman
{

    struct DvlData
    {
        // Velocity report (wrz)
        float vx, vy, vz;              // m/s
        char valid;                    // 'y' or 'n'
        float altitude;                // m
        float fom;                     // m/s
        float covariance[9];           // (m/s)^2
        uint64_t time_of_validity;     // microseconds
        uint64_t time_of_transmission; // microseconds
        float time;                    // ms
        uint8_t status;                // bit mask

        // Transducer reports (wru) - up to 4 beams
        struct DvlTransducer
        {
            int id;
            float velocity; // m/s
            float distance; // m
            float rssi;     // dBm
            float nsd;      // dBm
            bool beam_valid;
        } transducers[4];

        // Dead reckoning report (wrp)
        float dr_ts;                     // seconds
        float dr_x, dr_y, dr_z;          // m
        float dr_std;                    // m
        float dr_roll, dr_pitch, dr_yaw; // degrees
        uint8_t dr_status;

        // Metadata
        bool velocity_available;
        bool transducers_available;
        bool dead_reckoning_available;
    };

    class Dvl
    {
    public:
        Dvl(HardwareSerial &serial, unsigned long baud = DVL_SERIAL_BAUD);
        bool init();
        bool update();
        void read(DvlData &out);

    private:
        HardwareSerial &_serial;
        unsigned long _baud;
    static constexpr size_t DVL_BUFFER_SIZE = 256;
    char _buffer[DVL_BUFFER_SIZE];
    size_t _buffer_pos;
        DvlData _data;

        bool parseMessage(const char *msg, size_t len);
        void parseWRZ(const char *data, size_t len);
        void parseWRX(const char *data, size_t len);
        void parseWRU(const char *data, size_t len);
        void parseWRP(const char *data, size_t len);
    };

} // namespace Batman

#endif
