# 视觉识别模块 (vision) v1.0.0
# 独立编译：cd vision && mkdir build && cd build && cmake .. && make
cmake_minimum_required(VERSION 3.16)
project(rm_vision CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(OpenCV REQUIRED)
include_directories(include)
add_executable(rm_vision
    src/main.cpp
    src/digit_recognizer.cpp
    src/light_board_recognizer.cpp
    src/serial_sender.cpp)
target_link_libraries(rm_vision ${OpenCV_LIBS})
