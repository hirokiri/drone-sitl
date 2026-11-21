# The node is a Rust crate of the Cargo workspace in ros2_ws/. This wrapper
# lets colcon build and install it like any other package: it runs cargo and
# installs the binary where `ros2 run` and launch files look for it.
cmake_minimum_required(VERSION 3.20)
project(visual_matcher NONE)

find_package(ament_cmake REQUIRED)

set(CARGO_WORKSPACE "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(CARGO_TARGET_DIR "${CARGO_WORKSPACE}/target")

# Always run cargo: it decides by itself whether anything is out of date.
add_custom_target(visual_matcher_cargo ALL
  COMMAND cargo build --quiet --release --locked --package visual_matcher
          --target-dir "${CARGO_TARGET_DIR}"
  WORKING_DIRECTORY "${CARGO_WORKSPACE}"
  COMMENT "cargo build --release --package visual_matcher"
  VERBATIM
)

install(PROGRAMS "${CARGO_TARGET_DIR}/release/visual_matcher"
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
