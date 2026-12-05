cmake_minimum_required(VERSION 2.8.3)
project(celula_integrada)

# Compativel com ROS Hydro (robo), Melodic e Noetic (notebooks).
# Por isso: package.xml formato 1 e install(PROGRAMS) em vez de catkin_install_python.
find_package(catkin REQUIRED COMPONENTS rospy actionlib actionlib_msgs message_generation)

add_action_files(DIRECTORY action FILES TransferPiece.action)
generate_messages(DEPENDENCIES actionlib_msgs)

catkin_package(CATKIN_DEPENDS rospy actionlib actionlib_msgs message_runtime)

install(PROGRAMS
  scripts/maestro.py
  scripts/tm_node.py
  scripts/ihm_server.py
  scripts/ordenacao.py
  scripts/celula_util.py
  scripts/analisar_log.py
  scripts/verificar_locais.py
  scripts/gravar_pose.py
  scripts/testar_pose.py
  scripts/tm_seguranca.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY launch config maps rviz env web
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
