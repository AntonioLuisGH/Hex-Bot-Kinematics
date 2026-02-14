# Hex-Bot: AI-Powered Educational Hexapod

**Hex-Bot** is an innovative robotics project that combines advanced structural kinematics with artificial intelligence to offer a unique platform for learning and entertainment. 

Designed as a multi-disciplinary engineering challenge, Hex-Bot features a custom 3D-printed chassis, 18 Degrees of Freedom (DoF) driven by servomotors, and a sensor suite managed by a Raspberry Pi 4. The complete system integrates computer vision (facial and object recognition) with complex, dynamically calculated gait generation.

## Simulation & Demonstration

*Click the image below to watch the Hexapod kinematic simulation in action:*

<video width="100%" controls>
  <source src="assets/Hexapod_Robot_Simulation.mp4" type="video/mp4">
  Your browser does not support the video tag.
</video>

*(If the video does not load, you can view the raw file [here](assets/Hexapod_Robot_Simulation.mp4)).*

## Scope of this Repository: The Kinematics Engine

The Hex-Bot project as a whole consists of high-level AI layers (written in Python) and low-level hardware control. **This specific repository contains the C++ low-level Kinematics and Hardware Abstraction Engine.**

While the Python layer handles the GUI, camera, and game logic, this C++ codebase acts as the physical brain of the robot, responsible for:
* **Hardware Abstraction:** Safely communicating with two I2C PCA9685 PWM drivers to manage 18 simultaneous servomotors (MG996R and SG90).
* **Inverse & Forward Kinematics:** Calculating the precise joint angles (Coxa, Femur, Tibia) required to place any of the six feet at a specific (X, Y, Z) coordinate in 3D space.
* **Gait Generation:** Using time-delta state machines to generate smooth, non-blocking parabolic and rectilinear trajectories for walking (Tripod gait), turning, and dynamic height adjustments.
* **Simulation Integration:** Connecting directly with CoppeliaSim via the ZeroMQ remote API to validate mathematical models before physical deployment.

## 🛠️ Hardware Requirements for this Module
* 1x Raspberry Pi 4 (or equivalent Linux SBC with I2C enabled)
* 2x PCA9685 16-Channel PWM Controllers (Configured to addresses `0x40` and `0x41`)
* 18x Servomotors (e.g., MG996R)
* Adequate power delivery system (capable of ~13.5A sustained current for servos)

## Project Architecture

This project uses a modern C++17 structure built with CMake:

* `/include`: Contains all `.hpp` header files (Data structures, configuration constants, and class definitions).
    * `/core`: `hexapod.hpp` (Main robot manager) and `config.hpp` (Single source of truth for robot physical dimensions).
    * `/hardware`: `pca9685.hpp` (I2C wrapper).
    * `/kinematics`: Mathematical matrices and IK/FK solvers.
* `/src`: Contains the corresponding `.cpp` implementation files.
* `CMakeLists.txt`: Build instructions.

## How to Build and Run

Ensure you have `cmake`, `make`, and `wiringPi` installed on your Raspberry Pi.

1. **Clone the repository:**
   ```bash
   git clone <your-repository-url>
   cd hexapod_project
   ```

2. **Create a build directory:**
   ```bash
   mkdir build && cd build
   ```

3. **Generate the build files and compile:**
   ```bash
   cmake ..
   make
   ```

4. **Run the executable (requires sudo for I2C hardware access):**
   ```bash
   sudo ./HexBot
   ```

## Acknowledgments
This project was developed as a University Collaborative Project at the Universidad de Sevilla. Special thanks to the USRacing team, laboratory technicians, and the professors of the Power Electronics and Integrated Projects courses for their guidance on battery management and power systems.
