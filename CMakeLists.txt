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
    src/gimbal_error_mapper.cpp
    src/yaw_opt.cpp
    src/protocol.cpp
    src/serial_port.cpp
    src/color_receiver.cpp
    src/aim_link.cpp
    src/aim_target.cpp
    src/target_tracker.cpp
    src/tracker1d.cpp
    src/angle_kalman_filter.cpp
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

add_executable(video_frame_dump tools/video_frame_dump.cpp)
target_link_libraries(video_frame_dump PRIVATE ${OpenCV_LIBS})

# 视觉 -> 电控 v1.0 串口帧、CRC 和角度量化测试
add_executable(test_protocol_v1
    tools/test_protocol_v1.cpp
    src/protocol.cpp
)

# 协议 v1.0 云台误差映射与 roll 交叉检查
add_executable(test_gimbal_error_mapper
    tools/test_gimbal_error_mapper.cpp
    src/gimbal_error_mapper.cpp
)
target_link_libraries(test_gimbal_error_mapper PRIVATE ${OpenCV_LIBS})

# 目标关联与 yaw/pitch/roll 角度跟踪测试
add_executable(test_target_tracker
    tools/test_target_tracker.cpp
    src/target_tracker.cpp
    src/tracker1d.cpp
    src/angle_kalman_filter.cpp
)
target_link_libraries(test_target_tracker PRIVATE ${OpenCV_LIBS})

# 小装甲板法向 yaw 一维优化：固定 pitch/roll/tvec，只精修法向 yaw
add_executable(test_yaw_opt
    tools/test_yaw_opt.cpp
    src/yaw_opt.cpp
    src/small_armor_pnp.cpp
)
target_link_libraries(test_yaw_opt PRIVATE ${OpenCV_LIBS})

# 六状态三轴角度线性卡尔曼：预测、更新、圆形新息和 NIS 门限
add_executable(test_angle_kalman_filter
    tools/test_angle_kalman_filter.cpp
    src/angle_kalman_filter.cpp
)

# 同一份 PnP CSV 上离线比较旧版三个一维滤波与六状态角度滤波
add_executable(angle_tracker_ab
    tools/angle_tracker_ab.cpp
    src/angle_kalman_filter.cpp
    src/tracker1d.cpp
)

