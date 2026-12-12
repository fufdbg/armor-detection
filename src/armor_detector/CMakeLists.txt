cmake_minimum_required(VERSION 3.8)
project(armor_detector)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# ---------------------------------------------------------------------------
# Stateless core library: OpenCV only. No rclcpp / cv_bridge / ROS messages.
# ---------------------------------------------------------------------------
add_library(armor_detector_core STATIC
  src/detector.cpp
  src/params.cpp
  src/result_io.cpp
)
target_include_directories(armor_detector_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(armor_detector_core PUBLIC ${OpenCV_LIBS})
target_compile_options(armor_detector_core PRIVATE -Wall -Wextra)

# ---------------------------------------------------------------------------
# Offline entry point (image -> result + marked image + json)
# ---------------------------------------------------------------------------
add_executable(armor_detector_offline src/offline_main.cpp)
target_link_libraries(armor_detector_offline PRIVATE armor_detector_core)

install(TARGETS armor_detector_core armor_detector_offline
  EXPORT export_armor_detector_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detector test/test_detector.cpp)
  target_link_libraries(test_detector armor_detector_core)
  target_compile_definitions(test_detector PRIVATE
    ARMOR_TEST_ASSET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../assets"
    ARMOR_TEST_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/config")
endif()

ament_export_include_directories(include)
ament_export_libraries(armor_detector_core)
ament_export_targets(export_armor_detector_core HAS_LIBRARY_TARGET)
ament_package()
