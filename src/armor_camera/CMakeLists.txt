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

# ---------------------------------------------------------------------------
# Hikrobot USB3 Vision camera node (optional: only built when MVS SDK exists)
# ---------------------------------------------------------------------------
set(MVS_SDK_ROOT "/opt/MVS" CACHE PATH "Hikrobot MVS SDK root")
if(EXISTS "${MVS_SDK_ROOT}/include/MvCameraControl.h" AND EXISTS "${MVS_SDK_ROOT}/lib/64/libMvCameraControl.so")
  add_executable(mvs_camera_node src/mvs_camera_node.cpp)
  target_include_directories(mvs_camera_node PRIVATE "${MVS_SDK_ROOT}/include")
  target_link_libraries(mvs_camera_node ${OpenCV_LIBS} "${MVS_SDK_ROOT}/lib/64/libMvCameraControl.so")
  set_target_properties(mvs_camera_node PROPERTIES
    BUILD_RPATH "${MVS_SDK_ROOT}/lib/64"
    INSTALL_RPATH "${MVS_SDK_ROOT}/lib/64")
  ament_target_dependencies(mvs_camera_node rclcpp sensor_msgs cv_bridge)
  install(TARGETS mvs_camera_node DESTINATION lib/${PROJECT_NAME})
  message(STATUS "MVS SDK found at ${MVS_SDK_ROOT}: mvs_camera_node enabled")
else()
  message(STATUS "MVS SDK not found at ${MVS_SDK_ROOT}: mvs_camera_node disabled")
endif()

ament_package()
