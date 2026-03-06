## projection-simulator


### 👥 Responsible

|Altayeb-Moh'd Al-Shedayfat |
| :---: |
|  [<img src="https://gitlab.kaust.edu.sa/uploads/-/system/user/avatar/1060/avatar.png?width=192" width="192">][as]|

[as]: https://gitlab.kaust.edu.sa/alsheda


### Background

This repository contains the software stack for the Projection TUV (Towed Underwater Vehicle), an underwater robotics platform developed at KAUST. The system consists of:

- **Surface Computer**: ROS 2 Humble workspace with packages for sensor integration, control, visualization, and experiment orchestration.
- **Firmware**: PlatformIO project targeting Teensy 4.1 for real-time control and actuator management.
- **Shared Packet Definitions**: Serialization headers for UDP communication between surface and underwater components.
- **Python Utilities**: Scripts for system identification experiments, data analysis, and control design.

The project uses Pixi for reproducible environment management and supports experiments like depth/pitch/roll/yaw control and LQR controller implementation.



### Objectives

- Develop robust control algorithms for underwater vehicle navigation and stabilization.
- Perform system identification experiments to model vehicle dynamics.
- Integrate computer vision and AI components for autonomous operation.
- Validate system performance through pool and field testing.

### Installation

1. Ensure Pixi is installed on your system.
2. Clone the repository and navigate to the project root.
3. For Surface Computer: `cd code/surface-computer && pixi install`
4. For Firmware: `cd code/firmware && pixi install`

### Building

- Surface Computer: `cd code/surface-computer && pixi run build`
- Firmware: `cd code/firmware && pixi run build`

### Running Experiments

Refer to `code/utils/docs/` for detailed guides on system identification and control experiments.



### Milestones 
- [Perform a dive-pool test](https://gitlab.kaust.edu.sa/risc/risclab/underwater-robotics/projection-tuv/-/milestones/1#tab-issues)

