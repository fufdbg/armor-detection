cmake_minimum_required(VERSION 3.8)
project(armor_detector_ros)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(armor_detector REQUIRED)
find_package(armor_interfaces REQUIRED)

add_executable(armor_detector_node src/detector_node.cpp)
target_link_libraries(armor_detector_node armor_detector::armor_detector_core ${OpenCV_LIBS})
ament_target_dependencies(armor_detector_node
  rclcpp
  sensor_msgs
  std_srvs
  cv_bridge
  armor_interfaces
)

install(TARGETS armor_detector_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
