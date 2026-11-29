cmake_minimum_required(VERSION 3.10)
# Outside the capstone's scope: Ben Woodhead's own research, toward his MASc thesis. Not a
# team deliverable, and nothing in the stack turns it on (only tracker:=mpc_data does).
#
# A Rust package, built the way aav_mpc_lag is: CMake only runs cargo and installs the
# result, so colcon, `ros2 run` and launch files treat mpc_data like any other node.
project(aav_mpc_data NONE)

find_package(ament_cmake REQUIRED)

find_program(CARGO cargo)
if(NOT CARGO)
  message(FATAL_ERROR "cargo not found: build with `pixi run build`, or install Rust 1.85 "
    "or newer with rustup (Ubuntu's apt cargo is too old for rclrs)")
endif()

# Build in colcon's build folder, not in src/. make's jobserver flags are dropped: cargo
# can't reach the jobserver from here, and says so.
set(CARGO_TARGET_DIR ${CMAKE_CURRENT_BINARY_DIR}/target)
add_custom_target(cargo_build ALL
  COMMAND ${CMAKE_COMMAND} -E env --unset=MAKEFLAGS --unset=MFLAGS --unset=CARGO_MAKEFLAGS
    CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
    ${CARGO} build --release --locked --quiet --bin mpc_data
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "cargo build --release --bin mpc_data"
  VERBATIM)

install(PROGRAMS ${CARGO_TARGET_DIR}/release/mpc_data
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # DeePC without ROS: the rank check, the QP on a known linear system, and the pretend
  # car (a lane change, a bend, the rank check tripping). cargo test -p data-mpc.
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(mpc_data_logic
    COMMAND ${CMAKE_COMMAND} -E env CARGO_TARGET_DIR=${CARGO_TARGET_DIR}
      ${CARGO} test --release --locked --quiet -p data-mpc
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    TIMEOUT 600
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO)
endif()

ament_package()
