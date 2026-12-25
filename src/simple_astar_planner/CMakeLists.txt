cmake_minimum_required(VERSION 3.8)
project(simple_astar_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
# Locates the CMake configuration files for the build system and every 
#library your code depends on. Place these before add_library, 
#ament_target_dependencies, and pluginlib_export_plugin_description_file.
find_package(ament_cmake REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pluginlib REQUIRED)

# =============================  Compiling the Plugin Library ================================================

# Compiles your .cpp file into a dynamically loaded shared library
# If you add another source file later (for example, a second planner or math helper file), 
#list it right under src/astar_planner.cpp
set(library_name ${PROJECT_NAME})
add_library(${library_name} SHARED
  src/astar_planner.cpp
)

# 3. Expose your package's include/ folder during build and after install
target_include_directories(${library_name} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Attaches the include folders, compiled libraries, 
# and link flags from all listed ROS 2/Nav2 packages to ${library_name}
ament_target_dependencies(${library_name}
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  tf2_ros
  pluginlib
)



# ============================= Plugin Registration & Installation ================================================

install(TARGETS ${library_name}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


# Registers global_planner_plugin.xml in the ROS 2 ament index under nav2_core so planner_server can discover your plugin name at startup
pluginlib_export_plugin_description_file(nav2_core global_planner_plugin.xml)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES global_planner_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)



# ============================= Exporting & Finalizing ================================================

ament_export_include_directories(include)
ament_export_libraries(${library_name})
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  tf2_ros
  pluginlib
)

ament_package()
