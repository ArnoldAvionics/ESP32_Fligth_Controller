# Host-Tests und Simulation (laeuft auf jedem PC, ohne ESP32)
#   cmake -S . -B build && cmake --build build
#   ./build/test_core    und    ./build/sim log.csv
cmake_minimum_required(VERSION 3.10)
project(esp32_fc_host CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

file(GLOB CORE_SRC ${CMAKE_CURRENT_SOURCE_DIR}/../src/core/*.cpp)
add_library(fc_core STATIC ${CORE_SRC})
target_include_directories(fc_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../src)

add_executable(test_core test_core.cpp)
target_link_libraries(test_core fc_core)

add_executable(sim sim.cpp)
target_link_libraries(sim fc_core)
