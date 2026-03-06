#ifndef __DEPTH_SENSOR_H_INCLUDED__
#define __DEPTH_SENSOR_H_INCLUDED__

#include <Wire.h>
#include "MS5837.h"
#include "batman/packet.h"

namespace Batman {
    struct DepthData {
        float depth;
        float temperature;
    };

    class DepthSensor {
    public:
        DepthSensor(TwoWire& i2c_bus);
        bool init();
        void read(DepthData& data);
    private:
        MS5837 _sensor;
        TwoWire& _i2c_bus;
    };
}
#endif