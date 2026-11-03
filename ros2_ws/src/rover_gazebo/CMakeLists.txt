cmake_minimum_required(VERSION 3.8)
project(rover_gazebo)
find_package(ament_cmake REQUIRED)
install(DIRECTORY worlds config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/sim_battery.py scripts/sim_battery_test.py
        scripts/scan_seam_filter.py scripts/scan_seam_filter_test.py DESTINATION lib/${PROJECT_NAME})
ament_package()
