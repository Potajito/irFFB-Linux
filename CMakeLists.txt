cmake_minimum_required(VERSION 3.20)
project(irffb_linux VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(IRFFB_PORTABLE "Build portable x86_64 binary without -march=native" OFF)
if(IRFFB_PORTABLE)
    add_compile_options(-O3 -mtune=generic -Wall -Wextra)
else()
    add_compile_options(-O3 -march=native -Wall -Wextra)
endif()

add_library(irffb_telemetry STATIC
    src/telemetry/irsdk_linux.cpp
    src/telemetry/yaml_parser.cpp
)
target_include_directories(irffb_telemetry PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

add_executable(test_telemetry
    tools/test_telemetry.cpp
)
target_link_libraries(test_telemetry PRIVATE irffb_telemetry)

add_executable(test_evdev_ff
    tools/test_evdev_ff.cpp
)
target_link_libraries(test_evdev_ff PRIVATE irffb_dsp)

find_package(Threads REQUIRED)

add_library(irffb_device STATIC
    src/device/uinput_wheel.cpp
    src/device/evdev_wheel.cpp
    src/device/wheel_link.cpp
)
target_include_directories(irffb_device PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(irffb_device PUBLIC
    Threads::Threads
)

add_library(irffb_dsp STATIC
    src/dsp/effects.cpp
    src/dsp/ffb_engine.cpp
    src/dsp/car_profiles.cpp
    src/dsp/adaptive_smoother.cpp
    src/dsp/dynamic_damping.cpp
    src/dsp/transient_enhancer.cpp
    src/dsp/nlms_predictor.cpp
)
target_include_directories(irffb_dsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(irffb_dsp PUBLIC
    irffb_device
)

add_executable(test_uinput_ff
    tools/test_uinput_ff.cpp
)
target_link_libraries(test_uinput_ff PRIVATE irffb_device)

add_executable(test_wheel_link
    tools/test_wheel_link.cpp
)
target_link_libraries(test_wheel_link PRIVATE irffb_device)

# Stand-in for a physical wheel, driven over stdin by the daemon e2e test.
add_executable(fake_wheel
    tools/fake_wheel.cpp
)
target_link_libraries(fake_wheel PRIVATE irffb_device)

add_executable(test_dsp
    tools/test_dsp.cpp
)
target_link_libraries(test_dsp PRIVATE irffb_dsp)

add_library(irffb_config STATIC
    src/config/settings.cpp
)
target_include_directories(irffb_config PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(irffb_config PUBLIC
    irffb_dsp
)

add_library(irffb_ipc STATIC
    src/daemon/ipc_server.cpp
)
target_include_directories(irffb_ipc PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(irffb_ipc PUBLIC
    irffb_config
)

add_executable(irffbd
    src/daemon/main.cpp
)
target_link_libraries(irffbd PRIVATE
    irffb_ipc
    irffb_telemetry
    irffb_dsp
    irffb_device
    Threads::Threads
)

add_executable(test_daemon_ipc
    tools/test_daemon_ipc.cpp
)
target_link_libraries(test_daemon_ipc PRIVATE
    irffb_ipc
)

add_executable(test_telemetry_unit
    tools/test_telemetry_unit.cpp
)
target_link_libraries(test_telemetry_unit PRIVATE
    irffb_telemetry
)

# Marvin Phase 5: Verification & Benchmarking Test Suite
add_executable(test_compression
    tests/test_compression.cpp
)
target_include_directories(test_compression PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_compression PRIVATE irffb_dsp)

add_executable(test_one_euro
    tests/test_one_euro.cpp
)
target_include_directories(test_one_euro PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_one_euro PRIVATE irffb_dsp)

add_executable(test_nlms_predictor
    tests/test_nlms_predictor.cpp
)
target_include_directories(test_nlms_predictor PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_nlms_predictor PRIVATE irffb_dsp)

add_executable(test_dynamic_damping
    tests/test_dynamic_damping.cpp
)
target_include_directories(test_dynamic_damping PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_dynamic_damping PRIVATE irffb_dsp)

add_executable(test_realtime_benchmarks
    tests/test_realtime_benchmarks.cpp
)
target_include_directories(test_realtime_benchmarks PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_realtime_benchmarks PRIVATE irffb_dsp Threads::Threads)

add_executable(test_insim_telemetry_replay
    tests/test_insim_telemetry_replay.cpp
)
target_include_directories(test_insim_telemetry_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
target_link_libraries(test_insim_telemetry_replay PRIVATE irffb_dsp)

include(GNUInstallDirs)

install(TARGETS irffbd
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(PROGRAMS scripts/irffb-proton
    DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(FILES systemd/irffbd.service
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/systemd/user
)
install(FILES udev/99-irffb-uinput.rules
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/udev/rules.d
)
install(FILES data/car_calibrations.bin
    DESTINATION ${CMAKE_INSTALL_DATADIR}/irffb
)

enable_testing()

add_test(NAME dsp_unit COMMAND test_dsp)
add_test(NAME compression_unit COMMAND test_compression)
add_test(NAME one_euro_unit COMMAND test_one_euro)
add_test(NAME nlms_predictor_unit COMMAND test_nlms_predictor)
add_test(NAME dynamic_damping_unit COMMAND test_dynamic_damping)
add_test(NAME realtime_benchmarks COMMAND test_realtime_benchmarks)
add_test(NAME insim_telemetry_replay COMMAND test_insim_telemetry_replay)
# dsp_unit and insim_telemetry_replay load the car calibration database; point
# them at it so they do not depend on the depth of the build directory.
set_tests_properties(dsp_unit insim_telemetry_replay PROPERTIES
    ENVIRONMENT "IRFFB_CALIBRATIONS_PATH=${CMAKE_CURRENT_SOURCE_DIR}/data/car_calibrations.bin"
)
add_test(NAME daemon_ipc_unit COMMAND test_daemon_ipc)
add_test(NAME telemetry_unit COMMAND test_telemetry_unit)
add_test(NAME uinput_ff_selftest COMMAND test_uinput_ff --self-test)
add_test(NAME wheel_link_reconnect COMMAND test_wheel_link)

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
    add_test(
        NAME gui_and_e2e
        COMMAND ${Python3_EXECUTABLE} -m pytest
            ${CMAKE_CURRENT_SOURCE_DIR}/gui/tests
    )
    set_tests_properties(gui_and_e2e PROPERTIES
        ENVIRONMENT "IRFFBD_BIN=$<TARGET_FILE:irffbd>;IRFFB_FAKE_WHEEL_BIN=$<TARGET_FILE:fake_wheel>;QT_QPA_PLATFORM=offscreen"
    )
endif()
