cmake_minimum_required(VERSION 3.20)
project(motion_tennis_physics VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(MOTION_TENNIS_BUILD_TESTS "Build the S1 fixture tests" ON)

# Shared warnings and floating-point settings. Contraction into fused
# multiply-add is disabled so replays do not depend on compiler choices.
add_library(motion_tennis_physics_options INTERFACE)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(motion_tennis_physics_options INTERFACE
        -Wall -Wextra -Wpedantic -Wconversion -Werror -ffp-contract=off)
elseif(MSVC)
    target_compile_options(motion_tennis_physics_options INTERFACE /W4 /WX /fp:strict)
endif()

add_library(motion_tennis_physics_core
    src/simulation.cpp
    src/input_scheduler.cpp
    src/tracking_pose_bridge.cpp
    src/batch_core.cpp)
target_include_directories(motion_tennis_physics_core PUBLIC include)
target_link_libraries(motion_tennis_physics_core PRIVATE motion_tennis_physics_options)

# Proposed ADR 0014 successor path (Pi racket input, Unity result routing,
# fusion and the dependency-free v0.3/v0.4 Protobuf codec). Kept separate from
# the historical v0.3 core.
add_library(motion_tennis_racket_input
    src/racket_input.cpp
    src/wire_codec.cpp
    src/fusion.cpp)
target_include_directories(motion_tennis_racket_input PUBLIC include)
target_link_libraries(motion_tennis_racket_input PRIVATE motion_tennis_physics_options)

# Pi node runtime (Linux sockets, one poll() loop) and its executable.
add_library(motion_tennis_pi_node src/pi_node.cpp)
target_link_libraries(motion_tennis_pi_node
    PUBLIC motion_tennis_racket_input
    PRIVATE motion_tennis_physics_options)
add_executable(pi_node apps/pi_node.cpp)
target_link_libraries(pi_node PRIVATE motion_tennis_pi_node motion_tennis_physics_options)

# Test doubles for the S1 slice; never linked into a runtime target.
add_library(motion_tennis_physics_fakes src/fakes.cpp)
target_link_libraries(motion_tennis_physics_fakes
    PUBLIC motion_tennis_physics_core
    PRIVATE motion_tennis_physics_options)

if(MOTION_TENNIS_BUILD_TESTS)
    enable_testing()
    add_executable(physics_s1_tests tests/s1_batch_core_tests.cpp)
    target_link_libraries(physics_s1_tests
        PRIVATE motion_tennis_physics_fakes motion_tennis_physics_options)
    add_test(NAME physics_s1_tests COMMAND physics_s1_tests)
    add_executable(tracking_bridge_tests tests/tracking_bridge_tests.cpp)
    target_link_libraries(tracking_bridge_tests
        PRIVATE motion_tennis_physics_fakes motion_tennis_physics_options)
    add_test(NAME tracking_bridge_tests COMMAND tracking_bridge_tests)
    add_executable(s1_game_fixture tests/s1_game_fixture.cpp)
    target_link_libraries(s1_game_fixture
        PRIVATE motion_tennis_physics_fakes motion_tennis_physics_options)
    add_test(NAME s1_game_fixture COMMAND s1_game_fixture)
    add_executable(racket_input_tests tests/racket_input_tests.cpp)
    target_link_libraries(racket_input_tests
        PRIVATE motion_tennis_racket_input motion_tennis_physics_options)
    add_test(NAME racket_input_tests COMMAND racket_input_tests)
    add_executable(wire_codec_tests tests/wire_codec_tests.cpp)
    target_link_libraries(wire_codec_tests
        PRIVATE motion_tennis_racket_input motion_tennis_physics_options)
    add_test(NAME wire_codec_tests COMMAND wire_codec_tests)
    add_executable(pi_node_tests tests/pi_node_tests.cpp)
    target_link_libraries(pi_node_tests
        PRIVATE motion_tennis_pi_node motion_tennis_physics_options)
    add_test(NAME pi_node_tests COMMAND pi_node_tests)
endif()
