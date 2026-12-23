cmake_minimum_required(VERSION 3.25)
project(srf_control VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_control_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_control_tests_default ${SRF_BUILD_TESTS})
endif()

# srf_engine::srf_engine comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf_engine::srf_engine)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout (fetched from GitHub when missing)")
  set(SRF_ENGINE_GIT_TAG "main" CACHE STRING "srf-engine branch or tag to fetch when there is no checkout")
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  if(EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
  else()  # not next to this repo: fetch it once on the first configure
    include(FetchContent)
    FetchContent_Declare(srf_engine GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-engine.git GIT_TAG ${SRF_ENGINE_GIT_TAG} GIT_SHALLOW TRUE)
    FetchContent_MakeAvailable(srf_engine)
  endif()
endif()

option(SRF_CONTROL_BUILD_TESTS "Build srf_control tests" ${_srf_control_tests_default})

# ros2_control / ros2_controllers: hardware interface (Control), read/write loop (ControlManager), controller_manager node and the built-in controllers.
add_library(srf_control STATIC
  src/control_manager.cpp
  src/controllers/diff_drive_controller.cpp
  src/controllers/forward_command_controller.cpp
  src/controllers/joint_state_broadcaster.cpp
  src/controllers/joint_trajectory_controller.cpp
  src/nodes/controller_manager_node.cpp
)
add_library(srf_control::srf_control ALIAS srf_control)
target_include_directories(srf_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_control PUBLIC srf_engine::srf_engine)
target_compile_options(srf_control PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_CONTROL_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_engine SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_control_tests
    tests/test_control.cpp
    tests/test_control_manager.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_control_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_control_tests PRIVATE srf_control::srf_control)
  target_compile_options(srf_control_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_control_tests COMMAND srf_control_tests)
endif()

install(TARGETS srf_control ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
