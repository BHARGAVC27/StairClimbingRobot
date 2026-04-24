cmake_minimum_required(VERSION 3.8)
project(stair_climber_description)

find_package(ament_cmake REQUIRED)

install(
  PROGRAMS
    scripts/teleop_keyboard.py
    scripts/stair_autonomy.py
    scripts/advanced_climbing.py
    scripts/record_demo.py
    scripts/play_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
