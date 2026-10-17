cmake_minimum_required(VERSION 3.8)
project(rover_description)
find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz meshes DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_urdf test/test_urdf.py)
  ament_add_pytest_test(test_cad_consistency test/test_cad_consistency.py)
endif()

ament_package()
