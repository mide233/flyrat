# SPDX-License-Identifier: MIT
cmake_minimum_required(VERSION 3.16)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

project(flyrat VERSION 0.2.0 LANGUAGES C CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(FLYRAT_STANDALONE ON)
else()
  set(FLYRAT_STANDALONE OFF)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)

# Lightweight Eigen-only rolling 3D occupancy grid + exact 3D ESDF, shared by
# both the control core (SafetyShield) and the full LoopMapper library.
add_library(flyrat_occupancy
  src/mapping/local_occupancy_grid.cpp)
add_library(flyrat::occupancy ALIAS flyrat_occupancy)
target_include_directories(flyrat_occupancy PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flyrat_occupancy PUBLIC Eigen3::Eigen)
target_compile_options(flyrat_occupancy PRIVATE -Wall -Wextra)

option(FLYRAT_BUILD_CORE "Build the attitude/MPC core (requires OSQP)" ON)
if(FLYRAT_BUILD_CORE)
  set(FLYRAT_OSQP_TARGET "")
  if(FLYRAT_STATIC_DEPS)
    find_path(FLYRAT_OSQP_INCLUDE_DIR osqp/osqp.h
      PATHS
        "${CMAKE_SYSROOT}/opt/ros/jazzy/include"
        "${CMAKE_SYSROOT}/usr/local/include"
        "${CMAKE_SYSROOT}/usr/include"
      NO_DEFAULT_PATH)
    find_library(FLYRAT_OSQP_LIBRARY NAMES libosqp.a osqp
      PATHS
        "${CMAKE_SYSROOT}/opt/ros/jazzy/lib"
        "${CMAKE_SYSROOT}/usr/local/lib"
        "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu"
      NO_DEFAULT_PATH)
    if(NOT FLYRAT_OSQP_INCLUDE_DIR OR NOT FLYRAT_OSQP_LIBRARY)
      message(FATAL_ERROR "Static OSQP not found under CMAKE_SYSROOT=${CMAKE_SYSROOT}")
    endif()
    if(NOT TARGET flyrat_osqp_static)
      add_library(flyrat_osqp_static STATIC IMPORTED GLOBAL)
      set_target_properties(flyrat_osqp_static PROPERTIES
        IMPORTED_LOCATION "${FLYRAT_OSQP_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${FLYRAT_OSQP_INCLUDE_DIR}"
        INTERFACE_LINK_LIBRARIES "m;Threads::Threads")
    endif()
    set(FLYRAT_OSQP_TARGET flyrat_osqp_static)
  else()
    find_package(osqp CONFIG QUIET HINTS /opt/ros/jazzy)
    if(osqp_FOUND)
      set(FLYRAT_OSQP_TARGET osqp::osqp)
    else()
      find_path(FLYRAT_OSQP_INCLUDE_DIR osqp/osqp.h
        HINTS /opt/ros/jazzy/include /usr/local/include /usr/include)
      find_library(FLYRAT_OSQP_LIBRARY NAMES osqp
        HINTS /opt/ros/jazzy/lib /usr/local/lib /usr/lib)
      if(NOT FLYRAT_OSQP_INCLUDE_DIR OR NOT FLYRAT_OSQP_LIBRARY)
        message(FATAL_ERROR "OSQP not found: install libosqp-dev or set OSQP_ROOT")
      endif()
      set(FLYRAT_OSQP_TARGET "${FLYRAT_OSQP_LIBRARY}")
    endif()
  endif()

  add_library(flyrat
    src/attitude_hold.cpp
    src/control/safety_shield.cpp
    src/control/se3_controller.cpp
    src/control/smooth_trajectory.cpp
    src/local_estimator.cpp
    src/ommpc.cpp
    src/rc_receiver.cpp)
  add_library(flyrat::flyrat ALIAS flyrat)

  target_include_directories(flyrat PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  if(FLYRAT_OSQP_INCLUDE_DIR)
    target_include_directories(flyrat PUBLIC "${FLYRAT_OSQP_INCLUDE_DIR}")
  endif()
  target_link_libraries(flyrat PUBLIC
    Threads::Threads
    Eigen3::Eigen
    flyrat_occupancy
    ${FLYRAT_OSQP_TARGET})
  target_compile_options(flyrat PRIVATE -Wall -Wextra)
endif()

# Monocular visual-inertial + downward ToF odometry backend (OpenVINS, GPL-3.0).
option(FLYRAT_WITH_OPENVINS "Build the OpenVINS mono-inertial+ToF odometry backend" ON)
option(FLYRAT_WITH_MAPPING "Build the loop-closure + 2.5D elevation mapping module" ON)
option(FLYRAT_STATIC_DEPS
  "Use static OpenCV/Ceres/Boost/glog/yaml-cpp from CMAKE_SYSROOT (cross builds)" OFF)

if(FLYRAT_WITH_OPENVINS OR FLYRAT_WITH_MAPPING)
  if(FLYRAT_STATIC_DEPS)
    set(FLYRAT_STATIC_PREFIX "${CMAKE_SYSROOT}/usr/local" CACHE PATH
      "Prefix of the minimal static OpenCV build")
    set(_flyrat_libdir "${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu")
    set(OpenCV_DIR "${FLYRAT_STATIC_PREFIX}/lib/cmake/opencv4" CACHE PATH "" FORCE)
    set(OpenCV_STATIC ON)
    find_package(OpenCV CONFIG QUIET COMPONENTS
      core imgproc imgcodecs highgui calib3d video features2d flann)
    if(NOT OpenCV_FOUND)
      message(FATAL_ERROR
        "Static OpenCV not found under ${FLYRAT_STATIC_PREFIX}.")
    endif()

    if(NOT TARGET gflags)
      add_library(gflags STATIC IMPORTED GLOBAL)
      set_target_properties(gflags PROPERTIES
        IMPORTED_LOCATION "${_flyrat_libdir}/libgflags.a"
        INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_SYSROOT}/usr/include")
    endif()
    if(NOT TARGET glog::glog)
      add_library(glog::glog STATIC IMPORTED GLOBAL)
      set_target_properties(glog::glog PROPERTIES
        IMPORTED_LOCATION "${_flyrat_libdir}/libglog.a"
        INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_SYSROOT}/usr/include"
        INTERFACE_LINK_LIBRARIES gflags)
    endif()
    if(NOT TARGET yaml-cpp)
      add_library(yaml-cpp STATIC IMPORTED GLOBAL)
      set_target_properties(yaml-cpp PROPERTIES
        IMPORTED_LOCATION "${_flyrat_libdir}/libyaml-cpp.a"
        INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_SYSROOT}/usr/include")
    endif()

    set(_flyrat_ceres_deps glog::glog gflags Threads::Threads)
    foreach(_ss_lib spqr cholmod cxsparse ccolamd colamd camd amd suitesparseconfig lapack lapack_atlas blas f77blas cblas atlas)
      if(EXISTS "${_flyrat_libdir}/lib${_ss_lib}.a")
        list(APPEND _flyrat_ceres_deps "${_flyrat_libdir}/lib${_ss_lib}.a")
      endif()
    endforeach()
    # Add static libgfortran.a and libgomp.a (from sysroot or cross toolchain)
    # so ATLAS/LAPACK/CHOLMOD have zero extra runtime .so dependencies on Buildroot.
    foreach(_gcc_rt libgfortran.a libgomp.a)
      file(GLOB _sysroot_rt "${CMAKE_SYSROOT}/usr/lib/gcc/*/*/${_gcc_rt}")
      if(_sysroot_rt)
        list(GET _sysroot_rt 0 _rt_path)
        list(APPEND _flyrat_ceres_deps "${_rt_path}")
      else()
        execute_process(
          COMMAND ${CMAKE_CXX_COMPILER} -print-file-name=${_gcc_rt}
          OUTPUT_VARIABLE _rt_path
          OUTPUT_STRIP_TRAILING_WHITESPACE)
        if(EXISTS "${_rt_path}")
          list(APPEND _flyrat_ceres_deps "${_rt_path}")
        endif()
      endif()
    endforeach()
    if(NOT TARGET flyrat_ceres_static)
      add_library(flyrat_ceres_static STATIC IMPORTED GLOBAL)
      set_target_properties(flyrat_ceres_static PROPERTIES
        IMPORTED_LOCATION "${_flyrat_libdir}/libceres.a"
        INTERFACE_INCLUDE_DIRECTORIES "${CMAKE_SYSROOT}/usr/include"
        INTERFACE_LINK_LIBRARIES "${_flyrat_ceres_deps}")
    endif()
    set(FLYRAT_CERES_TARGET flyrat_ceres_static)

    set(_flyrat_boost_libs "")
    foreach(_b_lib boost_filesystem boost_date_time boost_system)
      if(EXISTS "${_flyrat_libdir}/lib${_b_lib}.a")
        list(APPEND _flyrat_boost_libs "${_flyrat_libdir}/lib${_b_lib}.a")
      endif()
    endforeach()
    set(FLYRAT_BOOST_LIBS "${_flyrat_boost_libs}")
    set(FLYRAT_BOOST_INCLUDE_DIRS "${CMAKE_SYSROOT}/usr/include")

    set(FLYRAT_OPENCV_INCLUDE_DIRS "${OpenCV_INCLUDE_DIRS}" CACHE INTERNAL "")
    set(FLYRAT_OPENCV_LIBS "${OpenCV_LIBS}" CACHE INTERNAL "")
  else()
    find_package(OpenCV REQUIRED COMPONENTS
      core imgproc imgcodecs highgui calib3d video features2d flann)
    find_package(Ceres REQUIRED)
    find_package(Boost REQUIRED COMPONENTS system filesystem date_time)
    find_package(yaml-cpp QUIET)
    set(FLYRAT_CERES_TARGET Ceres::ceres)
    set(FLYRAT_BOOST_LIBS Boost::filesystem Boost::date_time Boost::system)
    set(FLYRAT_BOOST_INCLUDE_DIRS "${Boost_INCLUDE_DIRS}")
  endif()
endif()

if(FLYRAT_WITH_OPENVINS)
  set(OPENVINS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/openvins)
  set(OPENVINS_SOURCES
    # ov_core
    ${OPENVINS_DIR}/ov_core/src/cpi/CpiV1.cpp
    ${OPENVINS_DIR}/ov_core/src/cpi/CpiV2.cpp
    ${OPENVINS_DIR}/ov_core/src/feat/Feature.cpp
    ${OPENVINS_DIR}/ov_core/src/feat/FeatureDatabase.cpp
    ${OPENVINS_DIR}/ov_core/src/feat/FeatureInitializer.cpp
    ${OPENVINS_DIR}/ov_core/src/track/TrackBase.cpp
    ${OPENVINS_DIR}/ov_core/src/track/TrackDescriptor.cpp
    ${OPENVINS_DIR}/ov_core/src/track/TrackKLT.cpp
    ${OPENVINS_DIR}/ov_core/src/track/TrackSIM.cpp
    ${OPENVINS_DIR}/ov_core/src/types/Landmark.cpp
    ${OPENVINS_DIR}/ov_core/src/utils/print.cpp
    # ov_init
    ${OPENVINS_DIR}/ov_init/src/ceres/Factor_GenericPrior.cpp
    ${OPENVINS_DIR}/ov_init/src/ceres/Factor_ImageReprojCalib.cpp
    ${OPENVINS_DIR}/ov_init/src/ceres/Factor_ImuCPIv1.cpp
    ${OPENVINS_DIR}/ov_init/src/ceres/State_JPLQuatLocal.cpp
    ${OPENVINS_DIR}/ov_init/src/dynamic/DynamicInitializer.cpp
    ${OPENVINS_DIR}/ov_init/src/init/InertialInitializer.cpp
    ${OPENVINS_DIR}/ov_init/src/static/StaticInitializer.cpp
    # ov_msckf
    ${OPENVINS_DIR}/ov_msckf/src/core/VioManager.cpp
    ${OPENVINS_DIR}/ov_msckf/src/core/VioManagerHelper.cpp
    ${OPENVINS_DIR}/ov_msckf/src/state/Propagator.cpp
    ${OPENVINS_DIR}/ov_msckf/src/state/State.cpp
    ${OPENVINS_DIR}/ov_msckf/src/state/StateHelper.cpp
    ${OPENVINS_DIR}/ov_msckf/src/update/UpdaterHelper.cpp
    ${OPENVINS_DIR}/ov_msckf/src/update/UpdaterMSCKF.cpp
    ${OPENVINS_DIR}/ov_msckf/src/update/UpdaterSLAM.cpp
    ${OPENVINS_DIR}/ov_msckf/src/update/UpdaterZeroVelocity.cpp)

  add_library(flyrat_openvins STATIC ${OPENVINS_SOURCES})
  target_include_directories(flyrat_openvins PUBLIC
    $<BUILD_INTERFACE:${OPENVINS_DIR}/ov_core/src>
    $<BUILD_INTERFACE:${OPENVINS_DIR}/ov_init/src>
    $<BUILD_INTERFACE:${OPENVINS_DIR}/ov_msckf/src>
    $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>
    $<BUILD_INTERFACE:${FLYRAT_BOOST_INCLUDE_DIRS}>)
  target_compile_options(flyrat_openvins PRIVATE -w -fno-math-errno -fno-trapping-math)
  target_link_libraries(flyrat_openvins PUBLIC
    ${OpenCV_LIBS}
    ${FLYRAT_CERES_TARGET}
    ${FLYRAT_BOOST_LIBS}
    Threads::Threads
    Eigen3::Eigen)
endif()

add_library(flyrat_odometry src/odometry/odometry.cpp)
add_library(flyrat::odometry ALIAS flyrat_odometry)
target_include_directories(flyrat_odometry PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flyrat_odometry PUBLIC Threads::Threads Eigen3::Eigen)
target_compile_options(flyrat_odometry PRIVATE -Wall -Wextra -fno-math-errno -fno-trapping-math)
if(FLYRAT_WITH_OPENVINS)
  target_sources(flyrat_odometry PRIVATE src/odometry/openvins_backend.cpp)
  target_compile_definitions(flyrat_odometry PRIVATE FLYRAT_ODOMETRY_WITH_OPENVINS)
  target_link_libraries(flyrat_odometry PRIVATE flyrat_openvins)
endif()

# Loop closure (DBoW2 BRIEF + ORB fallback), 4-DoF Ceres PGO and loop-consistent
# 2.5D elevation grid + sparse 3D map.
if(FLYRAT_WITH_MAPPING)
  set(DBOW2_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/dbow2_brief/src)
  add_library(flyrat_dbow2_brief STATIC
    ${DBOW2_DIR}/DBoW/BowVector.cpp
    ${DBOW2_DIR}/DBoW/FBrief.cpp
    ${DBOW2_DIR}/DBoW/FeatureVector.cpp
    ${DBOW2_DIR}/DBoW/QueryResults.cpp
    ${DBOW2_DIR}/DBoW/ScoringObject.cpp
    ${DBOW2_DIR}/DUtils/Random.cpp
    ${DBOW2_DIR}/DUtils/Timestamp.cpp
    ${DBOW2_DIR}/DVision/BRIEF.cpp
    ${DBOW2_DIR}/VocabularyBinary.cpp)
  target_include_directories(flyrat_dbow2_brief PUBLIC
    $<BUILD_INTERFACE:${DBOW2_DIR}>
    $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>
    $<BUILD_INTERFACE:${FLYRAT_BOOST_INCLUDE_DIRS}>)
  target_compile_options(flyrat_dbow2_brief PRIVATE -w)
  target_link_libraries(flyrat_dbow2_brief PUBLIC ${OpenCV_LIBS})

  add_library(flyrat_mapping
    src/mapping/loop_mapper.cpp)
  add_library(flyrat::mapping ALIAS flyrat_mapping)
  target_include_directories(flyrat_mapping PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  target_include_directories(flyrat_mapping PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(flyrat_mapping PUBLIC
    Threads::Threads
    Eigen3::Eigen
    flyrat_occupancy
    PRIVATE
    flyrat_dbow2_brief
    ${OpenCV_LIBS}
    ${FLYRAT_CERES_TARGET})
  target_compile_options(flyrat_mapping PRIVATE -Wall -Wextra)
endif()

# Downward ToF height extraction and 1-D vertical Kalman filter.
add_library(flyrat_estimation
  src/estimation/imu_predictor.cpp
  src/estimation/tof_height.cpp
  src/estimation/vertical_kalman.cpp)
add_library(flyrat::estimation ALIAS flyrat_estimation)
target_include_directories(flyrat_estimation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flyrat_estimation PUBLIC Eigen3::Eigen flyrat_hardware)
target_compile_options(flyrat_estimation PRIVATE -Wall -Wextra)

# ST VL53L5CX user-space driver (ULD).
add_library(flyrat_vl53l5cx STATIC
  third_party/vl53l5cx/src/vl53l5cx_api.c
  third_party/vl53l5cx/src/vl53l5cx_plugin_detection_thresholds.c
  third_party/vl53l5cx/src/vl53l5cx_plugin_motion_indicator.c
  third_party/vl53l5cx/src/vl53l5cx_plugin_xtalk.c
  third_party/vl53l5cx/platform/platform.c)
target_include_directories(flyrat_vl53l5cx PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/vl53l5cx/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/vl53l5cx/platform>)

# Hardware abstraction: downward OV9281 mono MJPEG, MPP decoder, downward ToF, serial/TCP.
add_library(flyrat_hardware
  src/hardware/mono_jpeg_source.cpp
  src/hardware/mpp_jpeg_decoder.cpp
  src/hardware/serial_transport.cpp
  src/hardware/tcp_transport.cpp
  src/hardware/tof.cpp)
add_library(flyrat::flyrat_hardware ALIAS flyrat_hardware)
target_include_directories(flyrat_hardware PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flyrat_hardware PUBLIC Threads::Threads)
target_link_libraries(flyrat_hardware PRIVATE flyrat_vl53l5cx ${CMAKE_DL_LIBS})
target_compile_options(flyrat_hardware PRIVATE -Wall -Wextra)

# MSP protocol and scheduling.
add_library(flyrat_msp_interact
  src/msp_frame.cpp
  src/msp_parse.cpp
  src/msp_interact.cpp)
add_library(flyrat::flyrat_msp_interact ALIAS flyrat_msp_interact)
target_include_directories(flyrat_msp_interact PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(flyrat_msp_interact PUBLIC Threads::Threads)
target_compile_options(flyrat_msp_interact PRIVATE -Wall -Wextra)

target_link_libraries(flyrat_hardware PUBLIC flyrat_msp_interact)

set(FLYRAT_INSTALL_TARGETS
  flyrat_odometry flyrat_estimation flyrat_hardware flyrat_msp_interact
  flyrat_vl53l5cx flyrat_occupancy)
if(FLYRAT_BUILD_CORE)
  list(APPEND FLYRAT_INSTALL_TARGETS flyrat)
endif()
install(TARGETS ${FLYRAT_INSTALL_TARGETS}
  EXPORT flyrat_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib)
if(FLYRAT_WITH_OPENVINS)
  install(TARGETS flyrat_openvins
    EXPORT flyrat_targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
  install(FILES third_party/openvins/LICENSE third_party/openvins/README.md
    DESTINATION share/doc/flyrat)
endif()
if(FLYRAT_WITH_MAPPING)
  install(TARGETS flyrat_mapping flyrat_dbow2_brief
    EXPORT flyrat_targets
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib)
endif()
install(DIRECTORY include/ DESTINATION include)
install(FILES third_party/vl53l5cx/LICENSE DESTINATION share/doc/flyrat)
if(FLYRAT_STANDALONE)
  install(EXPORT flyrat_targets
    NAMESPACE flyrat:: DESTINATION lib/cmake/flyrat)
endif()

if(FLYRAT_STANDALONE)
  set(FLYRAT_BUILD_TESTS ON)
endif()
option(FLYRAT_BUILD_TESTS "Build libflyrat unit tests" OFF)
if(FLYRAT_STANDALONE)
  option(FLYRAT_BUILD_TOOLS "Build libflyrat command line tools" ON)
else()
  option(FLYRAT_BUILD_TOOLS "Build libflyrat command line tools" OFF)
endif()

if(FLYRAT_BUILD_TOOLS)
  add_executable(msp_interact_bench tools/msp_interact_bench.cpp)
  target_link_libraries(msp_interact_bench PRIVATE flyrat_msp_interact flyrat_hardware)
  target_compile_options(msp_interact_bench PRIVATE -Wall -Wextra)

  add_executable(tof_bench tools/tof_bench.cpp)
  target_link_libraries(tof_bench PRIVATE flyrat_hardware)
  target_compile_options(tof_bench PRIVATE -Wall -Wextra)
endif()

if(FLYRAT_BUILD_TESTS)
  enable_testing()
  add_executable(test_attitude_hold tests/test_attitude_hold.cpp)
  target_link_libraries(test_attitude_hold PRIVATE flyrat)
  target_compile_options(test_attitude_hold PRIVATE -Wall -Wextra)
  add_test(NAME test_attitude_hold COMMAND test_attitude_hold)

  add_executable(test_ommpc tests/test_ommpc.cpp)
  target_link_libraries(test_ommpc PRIVATE flyrat)
  target_compile_options(test_ommpc PRIVATE -Wall -Wextra)
  add_test(NAME test_ommpc COMMAND test_ommpc)

  add_executable(test_smooth_trajectory tests/test_smooth_trajectory.cpp)
  target_link_libraries(test_smooth_trajectory PRIVATE flyrat)
  target_compile_options(test_smooth_trajectory PRIVATE -Wall -Wextra)
  add_test(NAME test_smooth_trajectory COMMAND test_smooth_trajectory)

  add_executable(test_safety_shield tests/test_safety_shield.cpp)
  target_link_libraries(test_safety_shield PRIVATE flyrat)
  target_compile_options(test_safety_shield PRIVATE -Wall -Wextra)
  add_test(NAME test_safety_shield COMMAND test_safety_shield)

  add_executable(test_se3_controller tests/test_se3_controller.cpp)
  target_link_libraries(test_se3_controller PRIVATE flyrat)
  target_compile_options(test_se3_controller PRIVATE -Wall -Wextra)
  add_test(NAME test_se3_controller COMMAND test_se3_controller)

  add_executable(test_local_estimator tests/test_local_estimator.cpp)
  target_link_libraries(test_local_estimator PRIVATE flyrat)
  target_compile_options(test_local_estimator PRIVATE -Wall -Wextra)
  add_test(NAME test_local_estimator COMMAND test_local_estimator)

  add_executable(test_transport tests/test_transport.cpp)
  target_link_libraries(test_transport PRIVATE flyrat_hardware)
  target_compile_options(test_transport PRIVATE -Wall -Wextra)
  find_library(FLYRAT_UTIL_LIBRARY util)
  if(FLYRAT_UTIL_LIBRARY)
    target_link_libraries(test_transport PRIVATE ${FLYRAT_UTIL_LIBRARY})
  endif()
  add_test(NAME test_transport COMMAND test_transport)

  add_executable(test_msp_framing tests/test_msp_framing.cpp)
  target_link_libraries(test_msp_framing PRIVATE flyrat_msp_interact)
  target_compile_options(test_msp_framing PRIVATE -Wall -Wextra)
  add_test(NAME test_msp_framing COMMAND test_msp_framing)

  add_executable(test_msp_interact tests/test_msp_interact.cpp)
  target_link_libraries(test_msp_interact PRIVATE flyrat_msp_interact)
  target_compile_options(test_msp_interact PRIVATE -Wall -Wextra)
  add_test(NAME test_msp_interact COMMAND test_msp_interact)

  add_executable(test_hardware_headers tests/test_hardware_headers.cpp)
  target_link_libraries(test_hardware_headers PRIVATE flyrat_hardware)
  target_compile_options(test_hardware_headers PRIVATE -Wall -Wextra)
  add_test(NAME test_hardware_headers COMMAND test_hardware_headers)

  add_executable(test_sensor_protocol tests/test_sensor_protocol.cpp)
  target_include_directories(test_sensor_protocol PRIVATE include)
  target_compile_options(test_sensor_protocol PRIVATE -Wall -Wextra)
  add_test(NAME test_sensor_protocol COMMAND test_sensor_protocol)

  add_executable(test_tof_height tests/test_tof_height.cpp)
  target_link_libraries(test_tof_height PRIVATE flyrat_estimation)
  target_compile_options(test_tof_height PRIVATE -Wall -Wextra)
  add_test(NAME test_tof_height COMMAND test_tof_height)

  add_executable(test_vertical_kalman tests/test_vertical_kalman.cpp)
  target_link_libraries(test_vertical_kalman PRIVATE flyrat_estimation)
  target_compile_options(test_vertical_kalman PRIVATE -Wall -Wextra)
  add_test(NAME test_vertical_kalman COMMAND test_vertical_kalman)

  add_executable(test_imu_predictor tests/test_imu_predictor.cpp)
  target_link_libraries(test_imu_predictor PRIVATE flyrat_estimation)
  target_compile_options(test_imu_predictor PRIVATE -Wall -Wextra)
  add_test(NAME test_imu_predictor COMMAND test_imu_predictor)

  add_executable(test_odometry_api tests/test_odometry_api.cpp)
  target_link_libraries(test_odometry_api PRIVATE flyrat_odometry)
  target_compile_options(test_odometry_api PRIVATE -Wall -Wextra)
  target_compile_definitions(test_odometry_api PRIVATE
    FLYRAT_TEST_CAMERA_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/camera/ov9281_640x400.yaml")
  if(FLYRAT_WITH_OPENVINS)
    target_compile_definitions(test_odometry_api PRIVATE FLYRAT_TEST_OPENVINS=1)
  endif()
  add_test(NAME test_odometry_api COMMAND test_odometry_api)

  if(FLYRAT_WITH_OPENVINS)
    add_executable(test_openvins_integration tests/test_openvins_integration.cpp)
    target_link_libraries(test_openvins_integration PRIVATE flyrat_odometry ${OpenCV_LIBS})
    target_include_directories(test_openvins_integration PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_compile_options(test_openvins_integration PRIVATE -Wall -Wextra)
    target_compile_definitions(test_openvins_integration PRIVATE
      FLYRAT_TEST_CAMERA_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/configs/camera/ov9281_640x400.yaml")
    add_test(NAME test_openvins_integration COMMAND test_openvins_integration)
  endif()

  if(FLYRAT_WITH_MAPPING)
    add_executable(test_loop_mapper tests/test_loop_mapper.cpp)
    target_link_libraries(test_loop_mapper PRIVATE flyrat_mapping ${OpenCV_LIBS})
    target_include_directories(test_loop_mapper PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_compile_options(test_loop_mapper PRIVATE -Wall -Wextra)
    add_test(NAME test_loop_mapper COMMAND test_loop_mapper)

    add_executable(test_local_occupancy_grid tests/test_local_occupancy_grid.cpp)
    target_link_libraries(test_local_occupancy_grid PRIVATE flyrat_mapping)
    target_compile_options(test_local_occupancy_grid PRIVATE -Wall -Wextra)
    add_test(NAME test_local_occupancy_grid COMMAND test_local_occupancy_grid)
  endif()
endif()
