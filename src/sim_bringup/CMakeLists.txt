cmake_minimum_required(VERSION 3.8)
project(sim_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config models rviz
    DESTINATION share/${PROJECT_NAME})

# Generated worlds: built into build/, installed to share/sim_bringup/worlds.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
set(TOWN_SDF ${CMAKE_CURRENT_BINARY_DIR}/worlds/town.sdf)
add_custom_command(
  OUTPUT ${TOWN_SDF}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${CMAKE_CURRENT_BINARY_DIR}/worlds
  COMMAND Python3::Interpreter ${CMAKE_CURRENT_SOURCE_DIR}/worlds/generate_town.py ${TOWN_SDF}
  DEPENDS worlds/generate_town.py
  COMMENT "Generating town.sdf"
)
add_custom_target(worlds ALL DEPENDS ${TOWN_SDF})
install(FILES ${TOWN_SDF} DESTINATION share/${PROJECT_NAME}/worlds)

install(
  PROGRAMS scripts/move_target.py scripts/sim_viz.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
