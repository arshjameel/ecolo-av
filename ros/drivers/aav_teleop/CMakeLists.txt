cmake_minimum_required(VERSION 3.10)
project(aav_teleop)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # The joystick's chain, with each joy_teleop (stock, ackermann): a pretend pad drives ego
  # through teleop_twist_joy (or ours) and twist_mux; frozen and silent stop it.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(joy_chain test/test_joy_chain.py TIMEOUT 420)
  # Which joystick driver teleop.launch.py starts (joy_teleop:=stock|ackermann), and with what.
  ament_add_pytest_test(teleop_launch test/test_teleop_launch.py TIMEOUT 60)
endif()

ament_package()
