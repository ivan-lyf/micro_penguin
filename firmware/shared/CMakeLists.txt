# Built two ways: as an ESP-IDF component for the chips, and on a computer for tests.
set(SRCS src/attitude.cpp src/body.cpp src/brain.cpp src/gait.cpp src/link.cpp
         src/policy.cpp src/servo_bus.cpp src/tilt_check.cpp src/voice.cpp)
if(ESP_PLATFORM)
  idf_component_register(SRCS ${SRCS} INCLUDE_DIRS include)
  target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -Wdouble-promotion)
  return()
endif()

cmake_minimum_required(VERSION 3.16)
project(penguin_shared CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
add_library(penguin_shared STATIC ${SRCS})
target_include_directories(penguin_shared PUBLIC include)
set_target_properties(penguin_shared PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(penguin_shared PRIVATE -Wall -Wextra -Wdouble-promotion)

enable_testing()
add_executable(unit_tests test/unit_tests.cpp)
target_link_libraries(unit_tests penguin_shared)
target_compile_options(unit_tests PRIVATE -fsanitize=address,undefined)
target_link_options(unit_tests PRIVATE -fsanitize=address,undefined)
add_test(NAME unit_tests COMMAND unit_tests)

# The same decision code as a library that the simulator test can load.
add_library(penguin_sim SHARED test/sim_api.cpp)
target_link_libraries(penguin_sim penguin_shared)
