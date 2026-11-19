cmake_minimum_required(VERSION 3.16.3)

project(Task_2)

set(CMAKE_CXX_STANDARD 17)

find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})
include_directories(${PROJECT_SOURCE_DIR})

add_executable(main src/main.cpp src/detector.cpp src/solver.cpp src/kalman.cpp)
target_link_libraries(main ${OpenCV_LIBS})