#include "batman/devices/DepthSensor.h"
#include "batman/config.h" // For FLUID_DENSITY

namespace Batman {

    DepthSensor::DepthSensor(TwoWire& i2c_bus) : _i2c_bus(i2c_bus) {}

    bool DepthSensor::init() {
        if (!_sensor.init()) {
            return false; 
        }

        _sensor.setFluidDensity(FLUID_DENSITY_SEAWATER);
        _sensor.setModel(MS5837::MS5837_30BA);
        return true;
    }

    void DepthSensor::read(DepthData& data) {
        _sensor.read(); 
        
        data.depth = _sensor.depth();
        data.temperature = _sensor.temperature();
    }

} // namespace Batman