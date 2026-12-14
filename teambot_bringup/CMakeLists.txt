cmake_minimum_required(VERSION 3.8)
project(teambot_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch rviz worlds models config maps DESTINATION share/${PROJECT_NAME})

# Hilfsskripte, aufrufbar mit "ros2 run teambot_bringup <skript>"
install(PROGRAMS
  scripts/save_map.sh
  scripts/set_initial_pose.sh
  scripts/apply_map_fixes.py
  scripts/mapping_tour.py
  scripts/new_round.sh
  DESTINATION lib/${PROJECT_NAME})
# von mapping_tour.py importiert
install(FILES
  scripts/frontier_search.py
  DESTINATION lib/${PROJECT_NAME})
install(
  DIRECTORY scripts/
  DESTINATION share/${PROJECT_NAME}/scripts
)
ament_package()
