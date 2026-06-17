cmake_minimum_required(VERSION 3.8)
  project(drone_health_monitoring)

  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(drone_health_interfaces REQUIRED)

  add_executable(simulated_lidar_driver_node src/simulated_lidar_driver_node.cpp)
  ament_target_dependencies(simulated_lidar_driver_node
    rclcpp
    std_msgs
    sensor_msgs
  )

  add_executable(lidar_obstacle_processor_node src/lidar_obstacle_processor_node.cpp)
  ament_target_dependencies(lidar_obstacle_processor_node
    rclcpp
    std_msgs
    sensor_msgs
  )

  add_executable(simulated_flow_sensor_node src/simulated_flow_sensor_node.cpp)
  ament_target_dependencies(simulated_flow_sensor_node
    rclcpp
    std_msgs
    geometry_msgs
  )
  add_executable(health_monitor_node src/health_monitor_node.cpp)
  target_include_directories(health_monitor_node PRIVATE include)
  ament_target_dependencies(health_monitor_node
    rclcpp
    std_msgs
    sensor_msgs
    geometry_msgs
    drone_health_interfaces
  )
  
  add_executable(safety_fusion_node src/safety_fusion_node.cpp)
  ament_target_dependencies(safety_fusion_node
    rclcpp
    std_msgs
    geometry_msgs
    drone_health_interfaces
  )

 add_executable(supervisor_node src/supervisor_node.cpp)
  ament_target_dependencies(supervisor_node
    rclcpp
    std_msgs
    drone_health_interfaces
  )

  add_executable(battery_node src/battery_node.cpp)
  ament_target_dependencies(battery_node
    rclcpp
    std_msgs
  )

  add_executable(network_monitor_node src/network_monitor_node.cpp)
  ament_target_dependencies(network_monitor_node
    rclcpp
    std_msgs
  )



  install(TARGETS
    simulated_lidar_driver_node
    lidar_obstacle_processor_node
    simulated_flow_sensor_node
    health_monitor_node
    safety_fusion_node
    supervisor_node
    battery_node
    network_monitor_node


    DESTINATION lib/${PROJECT_NAME}
  )

  install(DIRECTORY
    config
    DESTINATION share/${PROJECT_NAME}
  )
  
   install(PROGRAMS
    scripts/dashboard_bridge.py
    DESTINATION lib/${PROJECT_NAME}
  )

  install(DIRECTORY
    web
    DESTINATION share/${PROJECT_NAME}
  )


  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_lint_auto REQUIRED)
    set(ament_cmake_copyright_FOUND TRUE)
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()

    ament_add_gtest(test_string_health_status test/test_string_health_status.cpp)
    if(TARGET test_string_health_status)
      target_include_directories(test_string_health_status PRIVATE include)
      ament_target_dependencies(test_string_health_status drone_health_interfaces)
    endif()
  endif()

  ament_package()
