cmake_minimum_required(VERSION 3.16)
project(isdc_rpi_companion LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(isdc_companion_core STATIC
    src/aes128_kill.cpp
    src/activity_logger.cpp
    src/mavlink_uart.cpp
    src/lora_hardware.cpp
    src/camera_backend.cpp
)
target_include_directories(isdc_companion_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(isdc_companion_core PUBLIC Threads::Threads)
target_compile_options(isdc_companion_core PRIVATE -Wall -Wextra -Wpedantic)

add_executable(isdc_companion
    src/companion_main.cpp
)
target_link_libraries(isdc_companion PRIVATE isdc_companion_core)
target_compile_options(isdc_companion PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    add_executable(isdc_companion_tests
        tests/test_companion.cpp
    )
    target_link_libraries(isdc_companion_tests PRIVATE isdc_companion_core)
    target_compile_options(isdc_companion_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME isdc_companion_tests COMMAND isdc_companion_tests)
endif()
