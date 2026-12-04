find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets SerialPort)
if(QT_VERSION_MAJOR EQUAL 5)
    find_package(Qt5 5.15 REQUIRED COMPONENTS Widgets SerialPort)
else()
    find_package(Qt6 6.2 REQUIRED COMPONENTS Widgets SerialPort)
endif()

add_library(optical_link_widgets STATIC
    gui_types.hpp
    connection_worker.hpp connection_worker.cpp
    main_window.hpp main_window.cpp
)
set_target_properties(optical_link_widgets PROPERTIES AUTOMOC ON)
target_include_directories(optical_link_widgets PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(optical_link_widgets PUBLIC optical_link Qt${QT_VERSION_MAJOR}::Widgets Qt${QT_VERSION_MAJOR}::SerialPort)
if(MSVC)
    target_compile_options(optical_link_widgets PRIVATE /W4 /utf-8)
else()
    target_compile_options(optical_link_widgets PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(optical_link_gui main.cpp)
target_link_libraries(optical_link_gui PRIVATE optical_link_widgets)
if(MSVC)
    target_compile_options(optical_link_gui PRIVATE /utf-8)
endif()
set_target_properties(optical_link_gui PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")

if(BUILD_TESTING)
    find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Test Network)
    add_executable(gui_tests ../tests/gui_tests.cpp)
    set_target_properties(gui_tests PROPERTIES AUTOMOC ON)
    target_link_libraries(gui_tests PRIVATE optical_link_widgets Qt${QT_VERSION_MAJOR}::Test Qt${QT_VERSION_MAJOR}::Network)
    if(MSVC)
        target_compile_options(gui_tests PRIVATE /utf-8)
    endif()
    add_test(NAME gui_tests COMMAND gui_tests)
    set_tests_properties(gui_tests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen" TIMEOUT 90)
endif()
