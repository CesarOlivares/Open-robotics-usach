cmake_minimum_required(VERSION 3.8)
project(kr4_bringup)

# Paquete de arranque: no compila código, solo instala los launch, el
# puente Gazebo <-> ROS, el mundo y la configuración de RViz.
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bridge test/test_bridge.py)
endif()

ament_package()
