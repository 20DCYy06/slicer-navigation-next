cmake_minimum_required(VERSION 3.0.2)
project(slicer_operator_ui)
find_package(catkin REQUIRED COMPONENTS pluginlib rviz)
find_package(Qt5 ${rviz_QT_VERSION} EXACT REQUIRED COMPONENTS Gui)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS pluginlib rviz)

add_library(slicer_satellite_basemap SHARED src/satellite_basemap_display.cpp)
set_target_properties(slicer_satellite_basemap PROPERTIES AUTOMOC ON)
target_include_directories(slicer_satellite_basemap PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(slicer_satellite_basemap PRIVATE Qt5::Gui ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS scripts/operator_ui.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS slicer_satellite_basemap LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(FILES satellite_basemap_plugin.xml DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
