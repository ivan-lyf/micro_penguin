# Built two ways: as an ESP-IDF component for the chips, and on a computer for tests.
set(SRCS src/attitude.cpp src/bench.cpp src/body.cpp src/brain.cpp src/gait.cpp src/link.cpp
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
# Everything is built twice, once for each leg servo the config file knows.
foreach(kind "" _small)
set(shared penguin_shared${kind})
add_library(${shared} STATIC ${SRCS})
if(kind)
  target_compile_definitions(${shared} PUBLIC PENGUIN_LEG_SERVO=kScs0009)
else()
  target_compile_definitions(${shared} PUBLIC PENGUIN_LEG_SERVO=kHd1910)
endif()
target_include_directories(${shared} PUBLIC include)
set_target_properties(${shared} PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_options(${shared} PRIVATE -Wall -Wextra -Wdouble-promotion)

add_executable(unit_tests${kind} test/unit_tests.cpp)
target_link_libraries(unit_tests${kind} ${shared})
target_compile_options(unit_tests${kind} PRIVATE -fsanitize=address,undefined)
target_link_options(unit_tests${kind} PRIVATE -fsanitize=address,undefined)

# The same decision code as a library that the simulator test can load.
add_library(penguin_sim${kind} SHARED test/sim_api.cpp)
target_link_libraries(penguin_sim${kind} ${shared})
endforeach()

enable_testing()
add_test(NAME unit_tests COMMAND unit_tests)
add_test(NAME unit_tests_small COMMAND unit_tests_small)
