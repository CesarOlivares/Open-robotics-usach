cmake_minimum_required(VERSION 3.8)
project(kr4_description)

# Paquete solo de descripción: no compila código, solo instala archivos.
find_package(ament_cmake REQUIRED)

# Instala el modelo, las mallas, los launch y la configuración de RViz en
# install/kr4_description/share/kr4_description/, que es donde los busca
# get_package_share_directory() y $(find kr4_description).
install(
  DIRECTORY urdf meshes launch rviz config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # cpplint no aplica: el paquete no tiene código C++.
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  # Cinemática directa y límites del URDF contra la hoja de datos.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_robot_model test/test_robot_model.py)
endif()

ament_package()
