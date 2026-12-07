cmake_minimum_required(VERSION 3.10)
project(robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package (sensor_msgs REQUIRED)
find_package(roverc REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

#algo_node 
add_executable(algo_node src/algo_node.cpp)
target_link_libraries(algo_node PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(algo_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(algo_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
install(TARGETS algo_node
  DESTINATION lib/${PROJECT_NAME})

#trajectory
add_executable(trajectory src/trajectory.cpp)
target_link_libraries(trajectory PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(trajectory PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(trajectory PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
install(TARGETS trajectory
  DESTINATION lib/${PROJECT_NAME})

#tof_servoing
add_executable(tof_servoing src/tof_servoing.cpp src/TofServo.cpp)
target_link_libraries(tof_servoing PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(tof_servoing PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(tof_servoing PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
install(TARGETS tof_servoing
  DESTINATION lib/${PROJECT_NAME})

#color_probe
add_executable(color_probe src/color_probe.cpp src/line_follower.cpp src/tools.cpp)
target_link_libraries(color_probe PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(color_probe PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(color_probe PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
install(TARGETS color_probe
  DESTINATION lib/${PROJECT_NAME})

#line_servoing_front
add_executable(line_servoing_front src/line_servoing_front.cpp src/line_follower.cpp src/tools.cpp)
target_link_libraries(line_servoing_front PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(line_servoing_front PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(line_servoing_front PUBLIC c_std_99 cxx_std_17)
install(TARGETS line_servoing_front
  DESTINATION lib/${PROJECT_NAME})

#line_servoing_dual
add_executable(line_servoing_dual src/line_follower_dual.cpp src/line_follower.cpp src/tools.cpp)
target_link_libraries(line_servoing_dual PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(line_servoing_dual PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(line_servoing_dual PUBLIC c_std_99 cxx_std_17)
install(TARGETS line_servoing_dual
  DESTINATION lib/${PROJECT_NAME})

#line_challenge_1
add_executable(line_challenge_1 src/line_challenge_1.cpp src/line_follower.cpp src/tools.cpp)
target_link_libraries(line_challenge_1 PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(line_challenge_1 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(line_challenge_1 PUBLIC c_std_99 cxx_std_17)
install(TARGETS line_challenge_1
  DESTINATION lib/${PROJECT_NAME})

#challenge_2
add_executable(object_grasping_node
  src/object_grasping_node.cpp
  src/Grasper.cpp
  src/line_follower.cpp
  src/tools.cpp)
target_link_libraries(object_grasping_node PUBLIC rclcpp::rclcpp ${geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${roverc_TARGETS})
target_include_directories(object_grasping_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(object_grasping_node PUBLIC c_std_99 cxx_std_17)
install(TARGETS object_grasping_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()
