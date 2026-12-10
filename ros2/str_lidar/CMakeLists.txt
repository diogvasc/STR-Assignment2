cmake_minimum_required(VERSION 3.8)
# C is required: the Part I modules (.c) are compiled directly.
project(str_lidar C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)

# Repository root: reuse Part I src/ and include/ without copying.
set(REPO ${CMAKE_CURRENT_SOURCE_DIR}/../..)

add_executable(lidar_node
  src/lidar_node.cpp
  ${REPO}/src/leitura.c
  ${REPO}/src/obstaculos.c
  ${REPO}/src/caminho.c)
target_include_directories(lidar_node PRIVATE ${REPO}/include)
ament_target_dependencies(lidar_node rclcpp sensor_msgs)
target_link_libraries(lidar_node Threads::Threads m)

install(TARGETS lidar_node DESTINATION lib/${PROJECT_NAME})

ament_package()
