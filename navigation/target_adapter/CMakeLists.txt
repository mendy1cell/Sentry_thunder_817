cmake_minimum_required(VERSION 3.16)
project(target_adapter VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(${PROJECT_NAME}_core src/target_conversion.cpp)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_core geometry_msgs tf2)
target_compile_options(${PROJECT_NAME}_core PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

add_library(${PROJECT_NAME}_node_lib src/target_adapter_node.cpp)
set_target_properties(${PROJECT_NAME}_node_lib PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(${PROJECT_NAME}_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME}_node_lib ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}_node_lib
  auto_aim_interfaces geometry_msgs interfaces rclcpp tf2 tf2_ros)
target_compile_options(${PROJECT_NAME}_node_lib PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

add_executable(target_adapter_node src/main.cpp)
target_link_libraries(target_adapter_node ${PROJECT_NAME}_node_lib)
target_compile_options(target_adapter_node PRIVATE
  -Wall -Wextra -Wpedantic -Werror)

install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS target_adapter_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_target_conversion test/test_target_conversion.cpp)
  target_link_libraries(test_target_conversion ${PROJECT_NAME}_core)
  ament_target_dependencies(test_target_conversion geometry_msgs tf2)
  target_compile_options(test_target_conversion PRIVATE
    -Wall -Wextra -Wpedantic -Werror)

  ament_add_gtest(test_target_adapter_node test/test_target_adapter_node.cpp)
  target_link_libraries(test_target_adapter_node ${PROJECT_NAME}_node_lib)
  ament_target_dependencies(test_target_adapter_node
    auto_aim_interfaces geometry_msgs interfaces rclcpp tf2 tf2_ros)
  target_compile_options(test_target_adapter_node PRIVATE
    -Wall -Wextra -Wpedantic -Werror)
  set_tests_properties(test_target_adapter_node PROPERTIES
    TIMEOUT 120)
endif()

ament_package()
