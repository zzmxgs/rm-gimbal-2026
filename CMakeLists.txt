cmake_minimum_required(VERSION 3.22)
project(rm_gimbal_2026)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package (OpenCV REQUIRED)
find_package(Threads REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

add_executable(app
    src/main.cpp
    src/params.cpp
    src/light.cpp
    src/armor.cpp
    src/small_armor_pnp.cpp
    src/protocol.cpp
    src/serial_port.cpp
    src/color_receiver.cpp
    src/aim_link.cpp
    src/aim_target.cpp
    src/target_tracker.cpp
    src/tracker1d.cpp
)
target_link_libraries(app PRIVATE ${OpenCV_LIBS} Threads::Threads)

# 相机标定工具
add_executable(calib tools/calib.cpp)
target_link_libraries(calib PRIVATE ${OpenCV_LIBS})

# 最小标定程序
add_executable(calib_min tools/calib_min.cpp)
target_link_libraries(calib_min PRIVATE ${OpenCV_LIBS})

# 小装甲板 PnP、两组 IPPE 解和时序选择的无相机测试
add_executable(test_small_armor_pnp
    tools/test_small_armor_pnp.cpp
    src/small_armor_pnp.cpp
)
target_link_libraries(test_small_armor_pnp PRIVATE ${OpenCV_LIBS})

# MJPEG 原始录像转为普通 AVI，方便在电脑上查看
add_executable(mjpeg_to_avi tools/mjpeg_to_avi.cpp)
target_link_libraries(mjpeg_to_avi PRIVATE ${OpenCV_LIBS})

# 视觉 -> 电控 v1.0 串口帧、CRC 和角度量化测试
add_executable(test_protocol_v1
    tools/test_protocol_v1.cpp
    src/protocol.cpp
)

