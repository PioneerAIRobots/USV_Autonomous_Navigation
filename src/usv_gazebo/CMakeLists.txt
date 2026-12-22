cmake_minimum_required(VERSION 3.8)
project(usv_gazebo)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_library(usv_dynamics_plugin SHARED src/usv_dynamics_plugin.cpp)
ament_target_dependencies(usv_dynamics_plugin gazebo_dev gazebo_ros rclcpp std_msgs)

add_library(usv_wave_buoyancy_plugin SHARED src/wave_buoyancy_plugin.cpp)
ament_target_dependencies(usv_wave_buoyancy_plugin gazebo_dev)

add_library(usv_path_follower_plugin SHARED src/path_follower_plugin.cpp)
ament_target_dependencies(usv_path_follower_plugin gazebo_dev)

add_library(usv_water_visual_plugin SHARED src/water_visual_plugin.cpp)
ament_target_dependencies(usv_water_visual_plugin gazebo_dev)

install(TARGETS
  usv_dynamics_plugin usv_wave_buoyancy_plugin usv_path_follower_plugin usv_water_visual_plugin
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin)

# Ocean surface mesh is generated at build time (keeps a ~5 MB OBJ out of the source tree).
set(OCEAN_MESH ${CMAKE_CURRENT_BINARY_DIR}/ocean_grid.obj)
add_custom_command(
  OUTPUT ${OCEAN_MESH}
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_ocean_mesh.py ${OCEAN_MESH}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_ocean_mesh.py
  COMMENT "Generating ocean mesh")
add_custom_target(ocean_mesh ALL DEPENDS ${OCEAN_MESH})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY models worlds DESTINATION share/${PROJECT_NAME})
install(FILES ${OCEAN_MESH} DESTINATION share/${PROJECT_NAME}/models/ocean/meshes)

ament_export_include_directories(include)
ament_package()
