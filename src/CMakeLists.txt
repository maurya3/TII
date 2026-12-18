cmake_minimum_required(VERSION 3.8)
project(gem_learned_mpc)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(gem_model src/vehicle_model.cpp src/csv_utils.cpp)
target_include_directories(gem_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(data_collector_node src/data_collector_node.cpp)
target_link_libraries(data_collector_node gem_model)
ament_target_dependencies(data_collector_node rclcpp ackermann_msgs nav_msgs tf2 tf2_geometry_msgs)

add_executable(system_identifier_node src/system_identifier_node.cpp)
target_link_libraries(system_identifier_node gem_model Eigen3::Eigen)
ament_target_dependencies(system_identifier_node rclcpp)

add_executable(mpc_controller_node src/mpc_controller_node.cpp)
target_link_libraries(mpc_controller_node gem_model)
ament_target_dependencies(mpc_controller_node
  rclcpp ackermann_msgs nav_msgs geometry_msgs std_msgs tf2 tf2_geometry_msgs)

install(TARGETS gem_model data_collector_node system_identifier_node mpc_controller_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config data DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/plot_results.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(model_csv_test test/model_csv_test.cpp)
  target_link_libraries(model_csv_test gem_model)
  add_test(NAME model_csv_test COMMAND model_csv_test ${CMAKE_CURRENT_SOURCE_DIR}/data/example_path.csv)
endif()

ament_export_include_directories(include)
ament_export_libraries(gem_model)
ament_package()

