cmake_minimum_required(VERSION 3.8)
project(two_trajects_2_sitl)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(two_trajects_2_sitl src/two_trajects_2_sitl.cpp)

ament_target_dependencies(two_trajects_2_sitl
    rclcpp
    px4_msgs
)

install(TARGETS two_trajects_2_sitl
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
