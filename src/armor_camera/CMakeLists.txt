cmake_minimum_required(VERSION 3.8)
project(armor_camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

add_executable(camera_node src/camera_node.cpp)
target_link_libraries(camera_node ${OpenCV_LIBS})
ament_target_dependencies(camera_node rclcpp sensor_msgs cv_bridge)

add_executable(image_player src/image_player.cpp)
target_link_libraries(image_player ${OpenCV_LIBS})
ament_target_dependencies(image_player rclcpp sensor_msgs cv_bridge)

install(TARGETS camera_node image_player DESTINATION lib/${PROJECT_NAME})

ament_package()
