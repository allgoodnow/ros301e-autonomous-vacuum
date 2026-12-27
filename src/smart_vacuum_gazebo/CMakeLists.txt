cmake_minimum_required(VERSION 3.8)
project(smart_vacuum_gazebo)
find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf launch rviz worlds config DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(PROGRAMS scripts/odom_tf_broadcaster
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(model_contract test/test_model.py)
endif()
ament_package()
