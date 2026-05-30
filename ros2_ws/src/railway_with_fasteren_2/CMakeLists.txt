cmake_minimum_required(VERSION 3.5)

project(railway_with_fasteren_2)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(
  DIRECTORY config launch meshes rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS
    railway_with_fasteren_2/control_example.py
    railway_with_fasteren_2/depth_camera_example.py
    railway_with_fasteren_2/mycar_controller_example.py
    railway_with_fasteren_2/cart_gantry_coord_demo.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
