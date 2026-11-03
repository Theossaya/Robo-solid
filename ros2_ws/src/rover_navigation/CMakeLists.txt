cmake_minimum_required(VERSION 3.8)
project(rover_navigation)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config maps behavior_trees DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/explore_map.py scripts/mission_test.py scripts/nav_common.py
                 scripts/dock_detector.py scripts/dock_detector_test.py scripts/blocked_goal_test.py scripts/controller_test.py scripts/keepout_test.py DESTINATION lib/${PROJECT_NAME})
ament_package()
