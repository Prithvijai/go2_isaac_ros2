cmake_minimum_required(VERSION 3.8)
project(go2_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(rclcpp REQUIRED)
find_package(go2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_library(go2_gz_bridge SHARED src/go2_gz_bridge.cpp)
target_compile_features(go2_gz_bridge PUBLIC cxx_std_17)
target_include_directories(go2_gz_bridge PRIVATE include)
target_link_libraries(go2_gz_bridge PRIVATE
  gz-sim::gz-sim
  gz-plugin::register
  rclcpp::rclcpp
  ${go2_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()


install(TARGETS go2_gz_bridge
  LIBRARY DESTINATION lib
)

install (
  DIRECTORY launch worlds urdf
  DESTINATION share/${PROJECT_NAME}
  )

ament_package()
