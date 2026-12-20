cmake_minimum_required(VERSION 3.22)
project(rm_gimbal_2026)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(OpenCV_DIR "/usr/local/lib/cmake/opencv5")

find_package (OpenCV REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

add_executable(app
    src/main.cpp
    src/params.cpp
    src/light.cpp
    src/armor.cpp
)
target_link_libraries(app PRIVATE ${OpenCV_LIBS})
