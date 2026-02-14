# CMakeLists.txt
cmake_minimum_required(VERSION 3.10)

# Project Name and Language
project(HexBot VERSION 1.0 LANGUAGES CXX)

# Require C++17 standard for modern features
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# Define the include directory so the compiler knows where to find your .hpp files
include_directories(include)

# Find the wiringPi library
# In a professional environment, you would use a FindWiringPi.cmake module, 
# but for the Raspberry Pi, linking the library directly usually suffices.
find_library(WIRINGPI_LIBRARIES NAMES wiringPi)
if(NOT WIRINGPI_LIBRARIES)
    message(WARNING "wiringPi library not found! Code will not compile on this machine unless it's a Raspberry Pi with wiringPi installed.")
endif()

# Define the executable and its source files
# We will add the other .cpp files to this list as we create them
add_executable(HexBot
    src/main.cpp
    src/hardware/pca9685.cpp
    # src/kinematics/kinematics.cpp    (Uncomment as we build)
    # src/kinematics/matrix_math.cpp   (Uncomment as we build)
    # src/core/hexapod.cpp             (Uncomment as we build)
)

# Link the wiringPi library to your executable
target_link_libraries(HexBot ${WIRINGPI_LIBRARIES})