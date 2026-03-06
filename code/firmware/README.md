### Background

This folder contains a refactoring of the old `walrus` software, running on a teensy 4.1 onboard the TUV. The software manages the sensors (Imu, ping, leak) and the actuators (4 servo motors) of the TUV. It also has a `NetworkManager` communicating with a surface vehicle via AsynchUDP ethernet. 

The project is configured through `platformio` for pulling dependencies and it uses (for now) the arduino framework. We manage this project in a pixi enviornment. 

### Build and upload to your teensy

Assuming you have pixi (could be installed with a single command on all platforms - see [this link](https://pixi.sh/dev/installation/)), then all you need to do, 

```bash
git clone https://gitlab.kaust.edu.sa/risc/risclab/underwater-robotics/projection-tuv.git

cd projection-tuv 
git fetch && git checkout firmware
cd code/firmware
pixi run build
```

This will generate the necessary executables. Attach your teensy and do
```bash
pixi run upload
```

Once uploaded, you can monitor the log by doing
```bash
pixi run monitor
```

And you should see the log (below an example of a teensy without sensors)
```bash
===== Batman ROV Booting Up =====
5097 ms [Module::NETWORK] Initializing NetworkManager...
5097 ms [Module::ACTUATOR] Initializing ActuatorManager...
5097 ms [Module::ACTUATOR]   Actuators initialized.
5097 ms [Module::VEHICLE] IMU I2C read failed
5097 ms [Module::GLOBAL] ! FAILED to initialize IMU.
5108 ms [Module::GLOBAL] ! FAILED to initialize Depth Sensor.
5608 ms [Module::GLOBAL] ! FAILED to initialize Ping Sensor. Retrying...
5608 ms [Module::GLOBAL] ===== Boot failed. Entering failure state. =====
```


### What does this code do

This firmware implements a basic control system for the TUV, codenamed "Batman." It is architected in a modular, component-based C++ structure to be efficient, robust, and easily extensible. The system's primary responsibility is to serve as the low-level "brain" of the vehicle, interfacing with all onboard hardware and communicating with a high-level ROS-based control node on the surface vehicle.

The system is orchestrated by the `VehicleManager` class, which manages the main state machine and coordinates the various hardware and software components.

#### Core Components

The following modules are included:

**1. `NetworkManager`**

This class handles all network communication over the tether. It uses a non-blocking state machine to robustly manage the Ethernet connection.

*   **Connection:** On boot, it begins a non-blocking connection attempt, configured via `config.h` to use either DHCP or a static IP. If the connection is lost during operation (e.g., tether disconnect), it will automatically and continuously attempt to reconnect every 5 seconds without blocking the main control loop.
*   **Receiving Data:** It uses an asynchronous UDP socket to listen for incoming `InPacket` messages from the ROS `teensy_interface` node. Upon receiving a valid packet containing joystick commands, it uses a callback to instantly notify the `VehicleManager`. This asynchronous, zero-copy parsing model is highly efficient, minimizing latency between a command being sent and the vehicle reacting.
*   **Sending Data:** In the main loop, it sends an `OutPacket` struct via UDP back to the surface. This packet contains a consolidated, real-time snapshot of the vehicle's state, including all processed sensor data.

**2. `ActuatorManager`**

This class is solely responsible for translating high-level vehicle commands into low-level servo motor outputs. This isolates the complex control mixing logic from the rest of the system.

*   **Control Mixing:** The core of the actuator manager is a linear algebraic transformation. It takes the desired vehicle motion, represented as a joystick input vector $\mathbf{j}$, and maps it to the required servo command vector $\mathbf{s}$.

    The relationship is defined by the matrix-vector product:

    $$
    \mathbf{s} = A \mathbf{j}
    $$

    Where:
    - $\mathbf{s}$ is a 4x1 vector representing the commands for the four primary servos.
    - $A$ is a 4x3 control matrix that defines how roll, pitch, and yaw inputs are mixed. The current matrix is defined as:

      $$
      A = \begin{pmatrix}
      1 & -1 & -1 \\
      -1 & -1 & -1 \\
      1 & 1 & -1 \\
      -1 & 1 & -1
      \end{pmatrix}
      $$

    - $\mathbf{j}$ is the 3x1 input vector from the joystick:
      $$
      \mathbf{j} = \begin{pmatrix}
      \text{roll} \\
      \text{pitch} \\
      \text{yaw}
      \end{pmatrix}
      $$

*   **Output Scaling:** The resulting servo commands in $\mathbf{s}$ are then scaled to the standard PWM microsecond range (typically 1000-2000μs) and written to the appropriate hardware pins.
*   **Safety:** The class includes a `setNeutral()` method that commands all servos to their safe, middle position (1500μs). This is used by the `VehicleManager` in any failure state to ensure the vehicle is safe.

**3. Device Drivers (`devices/`)**

This directory represents the Hardware Abstraction Layer (HAL) of the firmware. Each physical sensor is wrapped in its own C++ class, hiding the low-level communication details (e.g., I²C, Serial) from the main application logic.

*   **`Imu`:** Manages the myAHRS+ sensor over the `Wire1` I²C bus. It is responsible for initializing the sensor and, in each loop, reading the compensated accelerometer, gyroscope, and quaternion data.
*   **`DepthSensor`:** Manages the Blue Robotics MS5837 pressure sensor over the primary `Wire` I²C bus. It reads the raw pressure and temperature, and using the configured fluid density (`FLUID_DENSITY_SEAWATER`), calculates the current depth in meters.
*   **`PingSensor`:** TODO the wrapper
*   **Leak Sensor:** TODO the wrapper

**4. `Logger`**

A structured, module-based logging system that allows for controllable verbosity. All status messages and errors from the various components are routed through this system. Log levels can be set independently for each module (`NETWORK`, `VEHICLE`, etc.), allowing for targeted debugging without flooding the serial console. In release builds, debug-level logs are compiled out to ensure maximum performance.