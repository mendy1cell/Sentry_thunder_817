cmake_minimum_required(VERSION 3.8)
project(pb_minco_smoother)

# 设置 C++ 标准
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
add_compile_options(-O3)
set(CMAKE_BUILD_TYPE "RELEASE")
# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

# interfaces 依赖（用于 MINCO 轨迹消息）
find_package(interfaces REQUIRED)

find_package(sensor_msgs REQUIRED)
find_package(dog_map REQUIRED)

# 设置库名称
set(library_name ${PROJECT_NAME}_core)

# 创建库
add_library(${library_name} SHARED
  src/minco_smoother.cpp
)

# 包含目录
target_include_directories(${library_name}
  PUBLIC
    "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
    "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
    ${EIGEN3_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS}
)

# 链接依赖
ament_target_dependencies(${library_name}
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  std_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pluginlib
  interfaces
)

target_link_libraries(${library_name}
  ${OpenCV_LIBS}
  dog_map::dog_map_core
)

# 导出插件描述文件
pluginlib_export_plugin_description_file(nav2_core minco_smoother_plugin.xml)

# 安装头文件
install(DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# 安装库
install(TARGETS ${library_name}
  EXPORT ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# 安装插件描述文件
install(FILES minco_smoother_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# 测试
if(BUILD_TESTING)
  # 本包含上游移植的 gcopter 头文件（ZJU-FAST-Lab 风格 + 自带 MIT
  # 版权头）与仓库既有 4 空格代码风格，default ROS 风格 linter（uncrustify/
  # cpplint/copyright）在这些文件上从未通过且无法在不改写上游代码的前提
  # 下通过——沿用 pb_nav2_plugins 的 AMENT_LINT_AUTO_EXCLUDE 先例排除，
  # 让 gtest 成为该包的有效质量门禁。
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_flake8
    ament_cmake_cpplint
    ament_cmake_copyright
  )
  ament_lint_auto_find_test_dependencies()

  # isPathSmoothable 纯函数单测（nav-stack-repair Todo 10）
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_is_path_smoothable test/test_is_path_smoothable.cpp)
  target_include_directories(test_is_path_smoothable PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${EIGEN3_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_is_path_smoothable dog_map::dog_map_core)
  ament_target_dependencies(test_is_path_smoothable
    rclcpp
    rclcpp_lifecycle
    nav2_core
    nav2_costmap_2d
    nav2_util
    nav_msgs
    geometry_msgs
    std_msgs
    sensor_msgs
    tf2
    tf2_ros
    tf2_geometry_msgs
    pluginlib
    interfaces
  )

  # 局部路径抖动回归：未知代价不作障碍、τ→T 映射一致
  ament_add_gtest(test_minco_regressions test/test_minco_regressions.cpp)
  target_include_directories(test_minco_regressions PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    ${EIGEN3_INCLUDE_DIRS}
    ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(test_minco_regressions ${OpenCV_LIBS} dog_map::dog_map_core)
  ament_target_dependencies(test_minco_regressions
    rclcpp
    nav2_costmap_2d
  )
endif()

# 导出
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(${library_name})
ament_export_targets(${library_name})
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  std_msgs
  sensor_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pluginlib
  Eigen3
  OpenCV
  dog_map
)

ament_package()
