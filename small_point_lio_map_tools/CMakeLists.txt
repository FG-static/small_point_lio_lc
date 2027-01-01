cmake_minimum_required(VERSION 3.8)
project(small_point_lio_map_tools VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(small_point_lio_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

add_executable(terrain_mapping_node
  src/terrain_mapping_main.cpp
  src/terrain_mapping_node.cpp
)

target_include_directories(terrain_mapping_node
  PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(terrain_mapping_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  small_point_lio_interfaces
  std_msgs
  visualization_msgs
)
target_link_libraries(terrain_mapping_node Eigen3::Eigen)

add_executable(portal_transit_node
  src/portal_transit_node.cpp
)

add_executable(fake_form_adapter_node
  src/fake_form_adapter_node.cpp
)

add_library(tsdf_mapping STATIC src/tsdf_mapping_node.cpp)
target_include_directories(tsdf_mapping PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(tsdf_mapping
  rclcpp
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

add_executable(tsdf_mapping_node src/tsdf_mapping_main.cpp)
target_link_libraries(tsdf_mapping_node tsdf_mapping)

target_include_directories(portal_transit_node
  PRIVATE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(portal_transit_node
  rclcpp
  nav_msgs
  small_point_lio_interfaces
  std_msgs
)

ament_target_dependencies(fake_form_adapter_node
  rclcpp
  small_point_lio_interfaces
  std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # DDA 遍历只用 C++17 标准库，单独验证几何计算，不链接节点和 ROS 通信库。
  add_executable(voxel_dda_demo examples/voxel_dda_demo.cpp)
  target_include_directories(voxel_dda_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

  ament_add_gtest(voxel_dda_test test/voxel_dda_test.cpp)
  if(TARGET voxel_dda_test)
    target_include_directories(voxel_dda_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(tsdf_mapping_node_test test/tsdf_mapping_node_test.cpp)
  if(TARGET tsdf_mapping_node_test)
    target_link_libraries(tsdf_mapping_node_test tsdf_mapping)
  endif()

  # 块哈希只用 C++17 标准库，单独验证负坐标分块和块内索引。
  ament_add_gtest(tsdf_block_hash_test test/tsdf_block_hash_test.cpp)
  if(TARGET tsdf_block_hash_test)
    target_include_directories(tsdf_block_hash_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  # 独立构造解析距离场，分开验证表面提取的几何误差与 ROS 消息发布。
  ament_add_gtest(tsdf_surface_test test/tsdf_surface_test.cpp)
  if(TARGET tsdf_surface_test)
    target_include_directories(tsdf_surface_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  endif()

  ament_add_gtest(terrain_mapping_node_test
    test/terrain_mapping_node_test.cpp
    src/terrain_mapping_node.cpp
  )
  if(TARGET terrain_mapping_node_test)
    target_include_directories(terrain_mapping_node_test
      PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
    ament_target_dependencies(terrain_mapping_node_test
      rclcpp
      geometry_msgs
      nav_msgs
      sensor_msgs
      small_point_lio_interfaces
      std_msgs
      visualization_msgs
    )
    target_link_libraries(terrain_mapping_node_test Eigen3::Eigen)
  endif()

  # 过洞状态机是纯逻辑头文件，测试无需链接节点源码。
  ament_add_gtest(portal_transit_state_machine_test
    test/portal_transit_state_machine_test.cpp
  )
  if(TARGET portal_transit_state_machine_test)
    target_include_directories(portal_transit_state_machine_test
      PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/include
    )
  endif()
endif()

install(TARGETS
  terrain_mapping_node
  portal_transit_node
  fake_form_adapter_node
  tsdf_mapping_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
