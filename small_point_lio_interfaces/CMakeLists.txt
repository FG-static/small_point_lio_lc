cmake_minimum_required(VERSION 3.8)
project(small_point_lio_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ScanToMapCorrection.msg"
  "msg/LocalTrackingMap.msg"
  "msg/TerrainCoveredRegion.msg"
  "msg/TerrainPortal.msg"
  "msg/TerrainFeatures.msg"
  "msg/TerrainTransitStatus.msg"
  DEPENDENCIES
    geometry_msgs
    sensor_msgs
    std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
