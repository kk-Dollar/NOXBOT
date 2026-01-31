# NOXBOT

NOXBOT is a modular robotics platform combining ROS 2-based software, STM32 microcontroller firmware, and ESP32 firmware for wireless communication and hardware control. This repository is organized for production-level development, separating software and hardware components for clarity and maintainability.

## Repository Structure

- `software/`  
  ROS 2 workspace and packages for robot control, simulation, and description.
  - `ros2_ws/`  
    Standard ROS 2 workspace layout.
    - `src/noxbot_bringup/`  
      Launch and configuration for bringing up the robot and simulation.
    - `src/noxbot_description_description/`  
      Robot URDF, meshes, and visualization configs.
    - `src/noxbot_hardware/`  
      ROS 2 hardware interface plugins and drivers.

- `hardware/`  
  Embedded firmware and hardware interface code.
  - `stm32/`  
    STM32CubeIDE project for low-level motor and sensor control.
  - `esp32/`  
    ESP-IDF project for wireless communication and micro-ROS bridge.
  - `hardware_interface/`  
    C++ code for hardware abstraction and ROS 2 integration.

## How It Works

- The ROS 2 stack (in `software/`) provides high-level control, simulation, and visualization.
- The STM32 firmware (in `hardware/stm32/`) handles real-time motor and sensor operations.
- The ESP32 firmware (in `hardware/esp32/`) bridges ROS 2 and the hardware via micro-ROS and WiFi/UART.
- The hardware interface code (in `hardware/hardware_interface/`) enables communication between ROS 2 and the embedded systems.

## Getting Started

1. Clone this repository:
   ```sh
git clone https://github.com/kk-Dollar/NOXBOT.git
cd NOXBOT
```
2. Build the ROS 2 workspace:
   ```sh
cd software/ros2_ws
colcon build
```
3. Open and build the STM32 project in STM32CubeIDE (`hardware/stm32/`).
4. Build and flash the ESP32 firmware using ESP-IDF (`hardware/esp32/`).

## Security
Sensitive files and credentials are excluded via `.gitignore`. Do not commit secrets or private keys.

## License
[Specify your license here]
# NOXBOT
# NOXBOT
# NOXBOT
