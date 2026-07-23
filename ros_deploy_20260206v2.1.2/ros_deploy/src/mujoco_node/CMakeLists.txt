cmake_minimum_required(VERSION 3.8)
project(mujoco_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(bodyctrl_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

include_directories(${CMAKE_CURRENT_SOURCE_DIR}/mujoco-3.3.7/include)

find_package(PkgConfig REQUIRED)
pkg_check_modules(GLFW REQUIRED glfw3)
find_package(OpenGL REQUIRED)

add_executable(mujoco_node src/mujoco_node.cpp)
target_link_libraries(mujoco_node
    ${CMAKE_CURRENT_SOURCE_DIR}/mujoco-3.3.7/lib/libmujoco.so
    ${GLFW_LIBRARIES}
    OpenGL::GL
)
ament_target_dependencies(mujoco_node
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    bodyctrl_msgs
    ament_index_cpp
)

install(TARGETS mujoco_node
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
