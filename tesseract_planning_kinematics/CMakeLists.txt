cmake_minimum_required(VERSION 3.16)
project(tesseract_planning_kinematics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tesseract REQUIRED COMPONENTS common collision environment geometry kinematics scene_graph srdf)
find_package(tesseract_monitoring REQUIRED)
find_package(tesseract_msgs REQUIRED)
find_package(tesseract_planning_conversions REQUIRED)
find_package(tesseract_planning_profile_msgs REQUIRED)
find_package(tesseract_planning_kinematics_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)

# Core: plain Tesseract, no ROS.
add_library(${PROJECT_NAME}_core SHARED src/kinematics_core.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  tesseract::common tesseract::collision tesseract::environment tesseract::geometry
  tesseract::kinematics tesseract::scene_graph tesseract::srdf)

# What the server's converters make of profile messages.
add_library(${PROJECT_NAME}_profiles SHARED src/profile_resolver.cpp)
target_include_directories(${PROJECT_NAME}_profiles PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")
target_link_libraries(${PROJECT_NAME}_profiles PUBLIC
  tesseract_planning_conversions::tesseract_planning_conversions
  ${tesseract_planning_profile_msgs_TARGETS})

add_executable(kinematics_service src/kinematics_service_node.cpp)
target_link_libraries(kinematics_service
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_profiles
  rclcpp::rclcpp
  tesseract_monitoring::tesseract_monitoring_environment
  ${tesseract_msgs_TARGETS}
  ${tesseract_planning_kinematics_msgs_TARGETS}
  tf2_eigen::tf2_eigen)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_profiles EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS kinematics_service DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  ament_add_gtest(test_kinematics_core test/test_kinematics_core.cpp TIMEOUT 120)
  target_link_libraries(test_kinematics_core ${PROJECT_NAME}_core ament_index_cpp::ament_index_cpp)
  ament_add_gtest(test_profile_resolver test/test_profile_resolver.cpp TIMEOUT 60)
  target_link_libraries(test_profile_resolver ${PROJECT_NAME}_profiles)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(tesseract)
ament_package()
