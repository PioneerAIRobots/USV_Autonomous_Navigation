cmake_minimum_required(VERSION 3.8)
project(usv_description)

find_package(ament_cmake REQUIRED)

set(PONTOON_MESH ${CMAKE_CURRENT_BINARY_DIR}/pontoon.stl)
add_custom_command(
  OUTPUT ${PONTOON_MESH}
  COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_pontoon_mesh.py ${PONTOON_MESH}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/scripts/gen_pontoon_mesh.py
  COMMENT "Generating pontoon mesh")
add_custom_target(pontoon_mesh ALL DEPENDS ${PONTOON_MESH})

install(DIRECTORY urdf DESTINATION share/${PROJECT_NAME})
install(FILES ${PONTOON_MESH} DESTINATION share/${PROJECT_NAME}/meshes)

ament_package()
