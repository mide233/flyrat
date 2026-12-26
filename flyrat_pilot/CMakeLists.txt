# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

# Emit compile_commands.json for clangd; .script/export_compile_commands.sh
# merges the per-project databases into one file at the repository root.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(flyrat_pilot VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Build the attitude/MPC core (Ommpc + Se3GeometricController + SmoothTrajectory
# + SafetyShield) with OSQP for both host and ARM64 cross builds.
set(FLYRAT_BUILD_CORE ON CACHE BOOL "" FORCE)
set(FLYRAT_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(FLYRAT_BUILD_TOOLS OFF CACHE BOOL "" FORCE)
option(FLYRAT_STATIC_DEPS
  "Link the static OpenCV/glog/yaml-cpp found in CMAKE_SYSROOT" OFF)
set(FLYRAT_ARM_CPU_FLAGS "" CACHE STRING
  "Optional ARM64 CPU flags (defaults to -mcpu=cortex-a76.cortex-a55 if CMAKE_CXX_FLAGS has none)")

if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  if(NOT FLYRAT_ARM_CPU_FLAGS STREQUAL "")
    separate_arguments(_flyrat_arm_flags NATIVE_COMMAND "${FLYRAT_ARM_CPU_FLAGS}")
  elseif(NOT CMAKE_CXX_FLAGS MATCHES "-mcpu=|-march=")
    set(_flyrat_arm_flags -mcpu=cortex-a76.cortex-a55)
  else()
    set(_flyrat_arm_flags "")
  endif()
endif()

# flyrat_pilot is the ROS-free program that runs on the real vehicle. It links
# the odometry, hardware and MSP layers straight from libflyrat, so it shares
# the exact same code path as the simulator without depending on ROS 2, Gazebo
# or colcon.
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../libflyrat"
                 "${CMAKE_CURRENT_BINARY_DIR}/libflyrat")

if(NOT FLYRAT_STATIC_DEPS)
  find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
  find_package(yaml-cpp REQUIRED)
  find_package(Eigen3 REQUIRED NO_MODULE)
else()
  # Re-run the package lookup in this directory so the imported targets are
  # visible here; the parent scope only sees their transitive link interface.
  find_package(OpenCV CONFIG REQUIRED COMPONENTS
    core imgproc imgcodecs highgui calib3d video features2d flann)
  set(OpenCV_INCLUDE_DIRS "${FLYRAT_OPENCV_INCLUDE_DIRS}")
endif()
find_package(Threads REQUIRED)

add_executable(flyrat_pilot
  src/main.cpp
  src/control/acro_controller.cpp
  src/control/velocity_controller.cpp
  src/app_options.cpp
  src/capture/camera_source.cpp
  src/capture/frame_decoder.cpp
  src/capture/replay_source.cpp
  src/control/control_thread.cpp
  src/core/body_camera.cpp
  src/core/frame_buffer.cpp
  src/core/imu_buffer.cpp
  src/diagnostics/trace_writer.cpp
  src/pipeline/pipeline_loop.cpp
  src/pipeline/vertical_pipeline.cpp
  src/sensor_bag.cpp
  src/slam/imu_converter.cpp
  src/slam/msp_link.cpp
  src/slam/pose_stream.cpp)
target_include_directories(flyrat_pilot PRIVATE src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(flyrat_pilot PRIVATE
  flyrat::flyrat
  flyrat::odometry
  flyrat::mapping
  flyrat::estimation
  flyrat::flyrat_msp_interact
  flyrat::flyrat_hardware
  ${OpenCV_LIBS}
  yaml-cpp
  Threads::Threads)
target_compile_options(flyrat_pilot PRIVATE -Wall -Wextra)
if(FLYRAT_STATIC_DEPS)
  # libosqp.a vendors SuiteSparse_config.c.o, which duplicates the same
  # symbols already linked from static libsuitesparseconfig.a (Ceres).
  target_link_options(flyrat_pilot PRIVATE -Wl,--allow-multiple-definition)
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND _flyrat_arm_flags)
  target_compile_options(flyrat_pilot PRIVATE ${_flyrat_arm_flags})
endif()

add_executable(flyrat_sensor_forwarder
  src/sensors/sensor_forwarder.cpp
  src/sensors/sensor_forwarder_main.cpp
  src/sensors/sensor_stream.cpp)
target_include_directories(flyrat_sensor_forwarder PRIVATE src)
target_link_libraries(flyrat_sensor_forwarder PRIVATE
  flyrat::flyrat_msp_interact
  flyrat::flyrat_hardware
  Threads::Threads)
target_compile_options(flyrat_sensor_forwarder PRIVATE -Wall -Wextra)

# Calibration recorder: raw MSP IMU counts and native MJPEG frames, with no
# calibration, axis mapping, time offset or image rectification applied.
add_executable(flyrat_raw_recorder
  src/raw/raw_bag.cpp
  src/raw/raw_recorder.cpp
  src/raw/raw_recorder_main.cpp
  src/sensors/sensor_stream.cpp)
target_include_directories(flyrat_raw_recorder PRIVATE src)
target_link_libraries(flyrat_raw_recorder PRIVATE
  flyrat::flyrat_msp_interact
  flyrat::flyrat_hardware
  Threads::Threads)
target_compile_options(flyrat_raw_recorder PRIVATE -Wall -Wextra)
execute_process(
  COMMAND git rev-parse --short HEAD
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/..
  OUTPUT_VARIABLE FLYRAT_GIT_COMMIT
  OUTPUT_STRIP_TRAILING_WHITESPACE
  ERROR_QUIET)
if(NOT FLYRAT_GIT_COMMIT)
  set(FLYRAT_GIT_COMMIT "unknown")
endif()
target_compile_definitions(flyrat_raw_recorder PRIVATE
  FLYRAT_GIT_COMMIT="${FLYRAT_GIT_COMMIT}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND _flyrat_arm_flags)
  target_compile_options(flyrat_raw_recorder PRIVATE ${_flyrat_arm_flags})
endif()

# Smallest continuous hardware-decode check: capture real MJPEG from the
# camera, decode every frame on the VPU and compare against OpenCV.
add_executable(decode_bench tools/decode_bench.cpp)
target_include_directories(decode_bench PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(decode_bench PRIVATE
  flyrat::flyrat_hardware
  ${OpenCV_LIBS}
  Threads::Threads)
target_compile_options(decode_bench PRIVATE -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND _flyrat_arm_flags)
  target_compile_options(decode_bench PRIVATE ${_flyrat_arm_flags})
endif()

# Also cross-compiled for ARM64 so we can benchmark real Cortex-A76 Ommpc
# latency directly on the Cubie A7Z.
add_executable(test_acro_controller
  tests/test_acro_controller.cpp
  src/control/acro_controller.cpp)
target_include_directories(test_acro_controller PRIVATE src)
target_link_libraries(test_acro_controller PRIVATE
  flyrat::flyrat
  flyrat::estimation
  Threads::Threads)
target_compile_options(test_acro_controller PRIVATE -Wall -Wextra)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND _flyrat_arm_flags)
  target_compile_options(test_acro_controller PRIVATE ${_flyrat_arm_flags})
endif()

# Controller maths is platform independent; register ctest on the host only.
if(NOT CMAKE_CROSSCOMPILING)
  enable_testing()
  add_executable(test_velocity_controller
    tests/test_velocity_controller.cpp
    src/control/velocity_controller.cpp)
  target_include_directories(test_velocity_controller PRIVATE src)
  target_link_libraries(test_velocity_controller PRIVATE
    flyrat::estimation
    Eigen3::Eigen)
  target_compile_options(test_velocity_controller PRIVATE -Wall -Wextra)
  add_test(NAME test_velocity_controller COMMAND test_velocity_controller)
  add_test(NAME test_acro_controller COMMAND test_acro_controller)
endif()
