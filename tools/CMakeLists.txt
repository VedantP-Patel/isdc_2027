cmake_minimum_required(VERSION 3.16)
project(isdc_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)

add_library(isdc_tools_net STATIC
    src/net_discovery.cpp
)
target_include_directories(isdc_tools_net PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(isdc_tools_net PUBLIC Threads::Threads)
target_compile_options(isdc_tools_net PRIVATE -Wall -Wextra -Wpedantic)

add_executable(rpi5_display src/rpi5_display.cpp)
target_link_libraries(rpi5_display PRIVATE isdc_tools_net)
target_compile_options(rpi5_display PRIVATE -Wall -Wextra -Wpedantic)

add_executable(deploy_rpi src/deploy_rpi.cpp)
target_link_libraries(deploy_rpi PRIVATE isdc_tools_net)
target_compile_options(deploy_rpi PRIVATE -Wall -Wextra -Wpedantic)

add_executable(bump_version src/bump_version.cpp)
target_link_libraries(bump_version PRIVATE isdc_tools_net)
target_compile_options(bump_version PRIVATE -Wall -Wextra -Wpedantic)

add_executable(pull_rpi_logs src/pull_rpi_logs.cpp)
target_link_libraries(pull_rpi_logs PRIVATE isdc_tools_net)
target_compile_options(pull_rpi_logs PRIVATE -Wall -Wextra -Wpedantic)

if(BUILD_TESTING)
    add_executable(isdc_tools_tests tests/test_tools.cpp)
    target_link_libraries(isdc_tools_tests PRIVATE isdc_tools_net)
    target_compile_options(isdc_tools_tests PRIVATE -Wall -Wextra -Wpedantic)
    add_test(NAME isdc_tools_tests COMMAND isdc_tools_tests)
endif()
