cmake_minimum_required(VERSION 3.8)
project(rog_map)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -g -fPIC")

add_definitions(-DROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")
add_definitions(-DORIGIN_AT_CORNER)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters)
find_package(pcl_conversions REQUIRED)

# Find TBB for parallel raycasting
find_package(TBB QUIET)
if(TBB_FOUND)
  message(STATUS "TBB found, enabling parallel raycasting")
  add_definitions(-DROG_USE_TBB)
else()
  message(STATUS "TBB not found, raycasting will be single-threaded")
endif()

# --- ROG-Map Core Static Library ---
set(ROG_MAP_CORE_SRCS
  src/rog_map/sliding_map.cpp
  src/rog_map/counter_map.cpp
  src/rog_map/inf_map.cpp
  src/rog_map/esdf_map.cpp
  src/rog_map/prob_map.cpp
  include/utils/raycaster.cpp
)

add_library(rog_map_core STATIC ${ROG_MAP_CORE_SRCS})
target_include_directories(rog_map_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rog_map_core PUBLIC
  ${PCL_LIBRARIES}
)
target_include_directories(rog_map_core SYSTEM PUBLIC
  ${Eigen3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
# rog_map_core needs rclcpp for Config parameter loading,
# and sensor_msgs/visualization_msgs/pcl_conversions for ESDF map visualization
ament_target_dependencies(rog_map_core PUBLIC rclcpp sensor_msgs visualization_msgs pcl_conversions)

if(TBB_FOUND)
  target_link_libraries(rog_map_core PUBLIC TBB::tbb)
endif()

# --- Common dependencies for executables ---
set(COMMON_AMENT_DEPS
  rclcpp std_msgs nav_msgs sensor_msgs geometry_msgs
  tf2_ros tf2_geometry_msgs
)

# --- ROG-Map ROS2 Wrapper Node ---
add_executable(rog_map_node src/rog_map/rog_map_ros2.cpp)
ament_target_dependencies(rog_map_node ${COMMON_AMENT_DEPS} visualization_msgs pcl_conversions)
target_link_libraries(rog_map_node rog_map_core ${PCL_LIBRARIES})

# --- Terrain Map Adapter Node ---
add_executable(rog_terrain_adapter src/rog_map/rog_terrain_adapter.cpp)
ament_target_dependencies(rog_terrain_adapter ${COMMON_AMENT_DEPS} pcl_conversions)
target_link_libraries(rog_terrain_adapter rog_map_core ${PCL_LIBRARIES})

install(TARGETS rog_map_core rog_map_node rog_terrain_adapter
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
