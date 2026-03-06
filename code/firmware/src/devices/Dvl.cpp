#include "batman/devices/Dvl.h"
#include <cstring>
#include <cctype>

namespace Batman
{
    Dvl::Dvl(HardwareSerial &serial, unsigned long baud)
        : _serial(serial), _baud(baud), _buffer_pos(0)
    {
        std::memset(_buffer, 0, DVL_BUFFER_SIZE);
        for (int i = 0; i < 4; ++i)
        {
            _data.transducers[i].id = i;
            _data.transducers[i].beam_valid = false;
        }
    }

    bool Dvl::init()
    {
        _serial.begin(_baud);
        return true; // assume OK
    }

    bool Dvl::update()
    {
        bool any = false;
        while (_serial.available())
        {
            char c = _serial.read();

            // Check for newline
            if (c == '\n' || c == '\r')
            {
                if (_buffer_pos > 0) // We have a complete message
                {
                    _buffer[_buffer_pos] = '\0'; // Null-terminate the string

                    // Trim trailing whitespace
                    char *end = _buffer + _buffer_pos - 1;
                    while (end > _buffer && std::isspace((unsigned char)*end))
                    {
                        *end = '\0';
                        end--;
                    }

                    // Trim leading whitespace
                    char *start = _buffer;
                    while (*start && std::isspace((unsigned char)*start))
                    {
                        start++;
                    }

                    if (std::strlen(start) > 0)
                    {
                        parseMessage(start, std::strlen(start));
                        any = true;
                    }

                    _buffer_pos = 0; // Reset buffer for next message
                }
            }
            // Add char to buffer if there's space
            else if (_buffer_pos < DVL_BUFFER_SIZE - 1)
            {
                _buffer[_buffer_pos++] = c;
            }
            else
            {
                // Buffer overflow! Discard and reset.
                _buffer_pos = 0;
                // Could log an error here if desired
            }
        }
        return any;
    }

    void Dvl::read(DvlData &out)
    {
        out = _data;
    }

    bool Dvl::parseMessage(const char *msg, size_t len)
    {
        // find comma
        const char *comma = nullptr;
        for (size_t i = 0; i < len; ++i)
        {
            if (msg[i] == ',')
            {
                comma = &msg[i];
                break;
            }
        }
        if (!comma)
            return false;
        size_t idlen = comma - msg;
        char id[4] = {0};
        if (idlen < sizeof(id))
            memcpy(id, msg, idlen);
        const char *payload = comma + 1;

        if (strcmp(id, "wrz") == 0)
        {
            parseWRZ(payload, len - (payload - msg));
            return true;
        }
        else if (strcmp(id, "wrx") == 0)
        {
            parseWRX(payload, len - (payload - msg));
            return true;
        }
        else if (strcmp(id, "wru") == 0)
        {
            parseWRU(payload, len - (payload - msg));
            return true;
        }
        else if (strcmp(id, "wrp") == 0)
        {
            parseWRP(payload, len - (payload - msg));
            return true;
        }
        return false;
    }

    void Dvl::parseWRZ(const char *data, size_t length)
    {
        const char *s = data;
        char *end;
        _data.vx = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.vy = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.vz = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.valid = *s;
        s += 2;
        _data.altitude = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.fom = strtod(s, &end);
        if (end == s)
            return;
        // Parse covariance (9 floats, separated by ;)
        for (int i = 0; i < 9; ++i)
        {
            s = end + 1;
            _data.covariance[i] = strtod(s, &end);
            if (end == s)
                return;
        }
        // Parse time_of_validity
        s = end + 1;
        _data.time_of_validity = strtol(s, &end, 10);
        if (end == s)
            return;
        // Parse time_of_transmission
        s = end + 1;
        _data.time_of_transmission = strtol(s, &end, 10);
        if (end == s)
            return;
        // Parse time
        s = end + 1;
        _data.time = strtod(s, &end);
        if (end == s)
            return;
        // Parse status
        s = end + 1;
        _data.status = strtol(s, &end, 10);
        _data.velocity_available = true;
    }

    void Dvl::parseWRX(const char *data, size_t length)
    {
        const char *s = data;
        char *end;
        _data.time = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.vx = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.vy = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.vz = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.fom = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.altitude = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.valid = *s;
        s += 2;
        _data.status = strtol(s, &end, 10);
        _data.velocity_available = true;
    }

    void Dvl::parseWRU(const char *data, size_t length)
    {
        const char *s = data;
        char *end;
        int id = strtol(s, &end, 10);
        if (end == s)
            return;
        s = end + 1;
        float velocity = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        float distance = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        float rssi = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        float nsd = strtod(s, &end);
        if (id >= 0 && id < 4)
        {
            _data.transducers[id].velocity = velocity;
            _data.transducers[id].distance = distance;
            _data.transducers[id].rssi = rssi;
            _data.transducers[id].nsd = nsd;
            _data.transducers[id].beam_valid = (distance >= 0);
            _data.transducers_available = true;
        }
    }

    void Dvl::parseWRP(const char *data, size_t length)
    {
        const char *s = data;
        char *end;
        _data.dr_ts = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_x = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_y = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_z = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_std = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_roll = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_pitch = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_yaw = strtod(s, &end);
        if (end == s)
            return;
        s = end + 1;
        _data.dr_status = strtol(s, &end, 10);
        _data.dead_reckoning_available = true;
    }

} // namespace Batman
