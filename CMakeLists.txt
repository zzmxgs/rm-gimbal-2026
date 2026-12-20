set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(OpenCV_DIR "/usr/local/lib/cmake/opencv5")

find_package (OpenCV REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/lib)

# 主程序：只改这个文件（main3.cpp）
add_executable(app src/main.cpp)
target_link_libraries(app PRIVATE ${OpenCV_LIBS})