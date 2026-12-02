cmake_minimum_required(VERSION 3.8)
project(cart_sim)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/check_motion.py
  scripts/run_mission.py
  scripts/check_mission.py
  scripts/pose_relay.py
  scripts/check_mission_fault.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/mission_io.py DESTINATION lib/${PROJECT_NAME})
ament_package()
