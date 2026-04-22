cmake_minimum_required(VERSION 3.8)
project(takeoff_hold_land_2_sitl)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(takeoff_hold_land_2_sitl src/takeoff_hold_land_2_sitl.cpp)

ament_target_dependencies(takeoff_hold_land_2_sitl
    rclcpp
    px4_msgs
)

install(TARGETS takeoff_hold_land_2_sitl
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
