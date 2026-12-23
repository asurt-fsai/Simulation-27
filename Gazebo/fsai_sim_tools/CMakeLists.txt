cmake_minimum_required(VERSION 3.16)
project(fsai_sim_tools)
find_package(ament_cmake REQUIRED)
install(PROGRAMS system-manager gazebo-mcp DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY asurt_gazebo DESTINATION lib/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
ament_package()
