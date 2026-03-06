#include "batman/VehicleManager.h"
#include <AsyncUDP_Teensy41.h>

using namespace Batman;

VehicleManager vehicleManager;

void setup()
{
  vehicleManager.init();
}

void loop()
{
  vehicleManager.update();
}