#include "core/hexapod.hpp"
#include <iostream>
#include <chrono>
#include <thread>
#include <wiringPi.h>

int main() {
    std::cout << "Starting Hex-Bot..." << std::endl;

    // wiringPi setup is still required once at the start of the program
    if (wiringPiSetup() == -1) {
        std::cerr << "Failed to setup wiringPi!" << std::endl;
        return 1;
    }

    try {
        // Instantiate the robot
        hexbot::core::Hexapod robot;
        
        // Initialize hardware and move to default stance
        robot.init();
        
        // Allow servos to reach home position
        std::this_thread::sleep_for(std::chrono::seconds(1));

        std::cout << "Robot ready! Entering main control loop." << std::endl;

        // Modern Non-Blocking Game Loop
        while (true) {
            // 1. Read Inputs (e.g., from Xbox controller python script)
            float joyX = 0.5f; // Placeholder for actual input
            float joyY = 0.0f; // Placeholder for actual input
            
            // 2. Update Robot State
            robot.walk(joyX, joyY);

            // 3. Sleep to maintain a consistent frame rate (e.g., 50Hz = 20ms)
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }

    } catch (const std::exception& e) {
        // Professional error catching. If I2C fails, we gracefully exit.
        std::cerr << "CRITICAL ERROR: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}