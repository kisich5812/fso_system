cmake_minimum_required(VERSION 3.20)
project(optical_link VERSION 0.1.0 LANGUAGES CXX)

add_library(optical_link
    src/crc8.cpp
    src/packet.cpp
    src/reed_solomon.cpp
    src/framing.cpp
    src/serial_port.cpp
    src/serial_transport.cpp
    src/udp_transport.cpp
    src/tx_queue.cpp
    src/sha256.cpp
    src/session.cpp
    src/hardware_check.cpp
)
target_include_directories(optical_link PUBLIC include)
target_compile_features(optical_link PUBLIC cxx_std_20)
set_target_properties(optical_link PROPERTIES CXX_EXTENSIONS OFF)
if(WIN32)
    target_link_libraries(optical_link PRIVATE ws2_32)
endif()

option(OPTICAL_LINK_SANITIZERS "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)
if(MSVC)
    target_compile_options(optical_link PRIVATE /W4 /permissive- /utf-8)
else()
    target_compile_options(optical_link PRIVATE -Wall -Wextra -Wpedantic -Wconversion -Wshadow)
    if(OPTICAL_LINK_SANITIZERS)
        target_compile_options(optical_link PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
        target_link_options(optical_link PUBLIC -fsanitize=address,undefined)
    endif()
endif()

add_executable(packet_demo examples/packet_demo.cpp)
target_link_libraries(packet_demo PRIVATE optical_link)

add_executable(transport_demo examples/transport_demo.cpp)
target_link_libraries(transport_demo PRIVATE optical_link)

add_executable(session_demo examples/session_demo.cpp)
target_link_libraries(session_demo PRIVATE optical_link)

add_executable(hardware_check examples/hardware_check.cpp)
target_link_libraries(hardware_check PRIVATE optical_link)

include(CTest)
if(BUILD_TESTING)
    add_executable(protocol_tests tests/protocol_tests.cpp)
    target_link_libraries(protocol_tests PRIVATE optical_link)
    add_test(NAME protocol_tests COMMAND protocol_tests)
    add_executable(transport_tests tests/transport_tests.cpp)
    target_link_libraries(transport_tests PRIVATE optical_link)
    add_test(NAME transport_tests COMMAND transport_tests)
    set_tests_properties(transport_tests PROPERTIES TIMEOUT 30)
    add_executable(session_tests tests/session_tests.cpp)
    target_link_libraries(session_tests PRIVATE optical_link)
    add_test(NAME session_tests COMMAND session_tests)
    set_tests_properties(session_tests PROPERTIES TIMEOUT 60)
    add_executable(hardware_check_tests tests/hardware_check_tests.cpp)
    target_link_libraries(hardware_check_tests PRIVATE optical_link)
    add_test(NAME hardware_check_tests COMMAND hardware_check_tests)
endif()

option(OPTICAL_LINK_BUILD_GUI "Build the Qt desktop application" OFF)
if(OPTICAL_LINK_BUILD_GUI)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.deps/qt5/usr/lib/x86_64-linux-gnu/cmake/Qt5/Qt5Config.cmake")
        list(APPEND CMAKE_PREFIX_PATH "${CMAKE_CURRENT_SOURCE_DIR}/.deps/qt5/usr")
    endif()
    add_subdirectory(gui)
endif()
