cmake_minimum_required(VERSION 3.16)
project(rm_gimbal_2026)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# The development VM has OpenCV 5 under /usr/local; the Pi uses system OpenCV 4.10.
# Use whichever installation is present on the target machine.
if(NOT DEFINED OpenCV_DIR AND EXISTS "/usr/local/lib/cmake/opencv5")
    set(OpenCV_DIR "/usr/local/lib/cmake/opencv5")
endif()

find_package(OpenCV REQUIRED)
message(STATUS "Using OpenCV ${OpenCV_VERSION} from ${OpenCV_DIR}")

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

add_executable(app
    src/main.cpp
    src/params.cpp
    src/light.cpp
    src/armor.cpp
)
target_link_libraries(app PRIVATE ${OpenCV_LIBS})

# Camera calibration tool
add_executable(calib tools/calib.cpp)
target_link_libraries(calib PRIVATE ${OpenCV_LIBS})

# Minimal calibration program
add_executable(calib_min tools/calib_min.cpp)
target_link_libraries(calib_min PRIVATE ${OpenCV_LIBS})
