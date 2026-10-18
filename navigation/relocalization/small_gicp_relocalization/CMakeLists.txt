cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Vendored small_gicp (upstream koide3/small_gicp @ 8a2d373, MIT) replaces
# the upstream FetchContent so the build never needs network access.
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(BUILD_BENCHMARKS OFF CACHE BOOL "" FORCE)
set(BUILD_PYTHON_BINDINGS OFF CACHE BOOL "" FORCE)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../thirdparty/small_gicp" "${CMAKE_CURRENT_BINARY_DIR}/thirdparty_small_gicp" EXCLUDE_FROM_ALL)

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ground_constraint
    test/test_ground_constraint.cpp
    src/ground_constraint.cpp
  )
  target_include_directories(test_ground_constraint PRIVATE include)
  ament_target_dependencies(test_ground_constraint Eigen3)
  ament_add_gtest(test_initial_guess
    test/test_initial_guess.cpp
    src/initial_guess.cpp
    src/ground_constraint.cpp
  )
  target_include_directories(test_initial_guess PRIVATE include)
  ament_target_dependencies(test_initial_guess Eigen3)
  ament_add_gtest(test_prior_map_transform
    test/test_prior_map_transform.cpp
    src/prior_map_transform.cpp
  )
  target_include_directories(test_prior_map_transform PRIVATE include)
  ament_target_dependencies(test_prior_map_transform Eigen3 PCL)
  # Upstream repo style (copyright headers differ, no repo clang configs):
  # keep the verbatim import un-linted; the gtests above remain the gate.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_copyright
    ament_cmake_clang_format
    ament_cmake_clang_tidy
    ament_cmake_uncrustify
    ament_cmake_cpplint
    ament_cmake_flake8
    ament_cmake_black
  )
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
  launch
  config
)
