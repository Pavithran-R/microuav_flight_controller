cmake_minimum_required(VERSION 3.16)
project(micro_uav_autonomy_lab LANGUAGES CXX)

option(ENABLE_ASAN_UBSAN "Build with AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
option(ENABLE_TSAN "Build with ThreadSanitizer" OFF)

find_package(Threads REQUIRED)

# Strictly portable C++17 core interface library (zero OS, hardware, or simulation deps)
add_library(uav_foundation INTERFACE)
target_include_directories(uav_foundation INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_compile_features(uav_foundation INTERFACE cxx_std_17)

# Host-only simulation environment & virtual sensor adapters (never linked by embedded target)
add_library(uav_simulation INTERFACE)
target_include_directories(uav_simulation INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(uav_simulation INTERFACE uav_foundation)

set(UAV_WARNINGS -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow)
set(UAV_SAN_FLAGS "")
if(ENABLE_ASAN_UBSAN)
    list(APPEND UAV_SAN_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer -g)
elseif(ENABLE_TSAN)
    list(APPEND UAV_SAN_FLAGS -fsanitize=thread -fno-omit-frame-pointer -g)
endif()

# Milestone 1: Minimal synthetic data-processing pipeline demonstration
add_executable(m1_foundation_demo apps/m1_foundation_demo.cpp)
target_link_libraries(m1_foundation_demo PRIVATE uav_foundation)
target_compile_options(m1_foundation_demo PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(m1_foundation_demo PRIVATE ${UAV_SAN_FLAGS})

# Milestone 2: Virtual warehouse & 8-modality synthetic sensor demonstration
add_executable(m2_sensor_sim_demo apps/m2_sensor_sim_demo.cpp)
target_link_libraries(m2_sensor_sim_demo PRIVATE uav_simulation)
target_compile_options(m2_sensor_sim_demo PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(m2_sensor_sim_demo PRIVATE ${UAV_SAN_FLAGS})

# Milestone 3: Integrated 8-module closed-loop SIL mission runner CLI
add_executable(uav_sim_cli apps/uav_sim_cli.cpp)
target_link_libraries(uav_sim_cli PRIVATE uav_simulation)
target_compile_options(uav_sim_cli PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(uav_sim_cli PRIVATE ${UAV_SAN_FLAGS})

# Milestone 4: Interactive dashboard JSON exporter, binary replay CLI, benchmarks & sizeof dumper
add_executable(uav_dashboard_export apps/uav_dashboard_export.cpp)
target_link_libraries(uav_dashboard_export PRIVATE uav_simulation)
target_compile_options(uav_dashboard_export PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(uav_dashboard_export PRIVATE ${UAV_SAN_FLAGS})

add_executable(uav_replay_cli apps/uav_replay_cli.cpp)
target_link_libraries(uav_replay_cli PRIVATE uav_simulation)
target_compile_options(uav_replay_cli PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(uav_replay_cli PRIVATE ${UAV_SAN_FLAGS})

add_executable(bench_autonomy benchmarks/bench_autonomy.cpp)
target_link_libraries(bench_autonomy PRIVATE uav_simulation)
target_compile_options(bench_autonomy PRIVATE -O2 ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(bench_autonomy PRIVATE ${UAV_SAN_FLAGS})

add_executable(sizeof_dump benchmarks/sizeof_dump.cpp)
target_link_libraries(sizeof_dump PRIVATE uav_foundation)
target_compile_options(sizeof_dump PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(sizeof_dump PRIVATE ${UAV_SAN_FLAGS})

# Automated unit, contract, concurrency, scheduler, simulation, module, mission, fault, and replay tests
add_executable(test_foundation tests/test_foundation.cpp)
target_link_libraries(test_foundation PRIVATE uav_foundation Threads::Threads)
target_compile_options(test_foundation PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_foundation PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_scheduler tests/test_scheduler.cpp)
target_link_libraries(test_scheduler PRIVATE uav_foundation)
target_compile_options(test_scheduler PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_scheduler PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_simulation tests/test_simulation.cpp)
target_link_libraries(test_simulation PRIVATE uav_simulation)
target_compile_options(test_simulation PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_simulation PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_modules tests/test_modules.cpp)
target_link_libraries(test_modules PRIVATE uav_foundation)
target_compile_options(test_modules PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_modules PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_integrated_mission tests/test_integrated_mission.cpp)
target_link_libraries(test_integrated_mission PRIVATE uav_simulation)
target_compile_options(test_integrated_mission PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_integrated_mission PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_fault_injection tests/test_fault_injection.cpp)
target_link_libraries(test_fault_injection PRIVATE uav_simulation)
target_compile_options(test_fault_injection PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_fault_injection PRIVATE ${UAV_SAN_FLAGS})

add_executable(test_logging_replay tests/test_logging_replay.cpp)
target_link_libraries(test_logging_replay PRIVATE uav_simulation)
target_compile_options(test_logging_replay PRIVATE ${UAV_WARNINGS} ${UAV_SAN_FLAGS})
target_link_options(test_logging_replay PRIVATE ${UAV_SAN_FLAGS})

enable_testing()
add_test(NAME m1_test_foundation        COMMAND test_foundation)
add_test(NAME m1_test_scheduler         COMMAND test_scheduler)
add_test(NAME m1_foundation_demo        COMMAND m1_foundation_demo)
add_test(NAME m2_test_simulation        COMMAND test_simulation)
add_test(NAME m2_sensor_sim_demo        COMMAND m2_sensor_sim_demo WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME m3_test_modules           COMMAND test_modules)
add_test(NAME m3_test_integrated        COMMAND test_integrated_mission)
add_test(NAME m3_uav_sim_cli_all        COMMAND uav_sim_cli --scenario all)
add_test(NAME m4_test_fault_injection   COMMAND test_fault_injection WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME m4_test_logging_replay    COMMAND test_logging_replay WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
add_test(NAME m4_uav_replay_cli         COMMAND uav_replay_cli --scenario nominal_warehouse WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
