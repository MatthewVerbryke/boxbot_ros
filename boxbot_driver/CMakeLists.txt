cmake_minimum_required(VERSION 3.8)
project(boxbot_driver)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

find_path(LIBSERIAL_INCLUDE_DIR NAMES libserial/SerialPort.h)
find_library(LIBSERIAL_LIBRARY NAMES serial)

if(NOT LIBSERIAL_INCLUDE_DIR OR NOT LIBSERIAL_LIBRARY)
  message(FATAL_ERROR "Could not find LibSerial headers and library")
endif()

#add_library(dynamixel src/dynamixel.cpp)
#target_include_directories(dynamixel PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#  $<INSTALL_INTERFACE:include>
#)
#ament_target_dependencies(dynamixel rclcpp)

#add_library(interface src/interface.cpp)
#target_include_directories(interface PUBLIC
#  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#  $<INSTALL_INTERFACE:include>
#)
#ament_target_dependencies(interface rclcpp)

add_library(sim_servo src/sim_servo.cpp)
target_include_directories(sim_servo PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(sim_servo rclcpp sensor_msgs std_msgs)

#add_executable(arbotix_node src/arbotix.cpp)
#target_link_libraries(arbotix_node dynamixel interface)
#ament_target_dependencies(arbotix_node rclcpp sensor_msgs)

add_executable(sim_arbotix_node src/sim_arbotix.cpp)
target_link_libraries(sim_arbotix_node sim_servo)
ament_target_dependencies(sim_arbotix_node rclcpp sensor_msgs)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
#  dynamixel
#  interface
  sim_servo
#  arbotix_node
  sim_arbotix_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(sim_servo)
ament_export_dependencies(rclcpp sensor_msgs std_msgs)
#ament_export_libraries(dynamixel interface sim_servo)
#ament_export_dependencies(rclcpp sensor_msgs std_msgs)

ament_package()
