cmake_minimum_required(VERSION 3.14)
project(orbit VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(ORBIT_WERROR "Treat warnings as errors" OFF)
option(ORBIT_SANITIZE "Build with AddressSanitizer and UBSan" OFF)

add_library(orbit_warnings INTERFACE)
target_compile_options(orbit_warnings INTERFACE -Wall -Wextra -Wpedantic -Wshadow)
if(ORBIT_WERROR)
  target_compile_options(orbit_warnings INTERFACE -Werror)
endif()
if(ORBIT_SANITIZE)
  target_compile_options(orbit_warnings INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(orbit_warnings INTERFACE -fsanitize=address,undefined)
endif()

file(GLOB ORBIT_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/src/*.cpp)
list(REMOVE_ITEM ORBIT_SOURCES ${CMAKE_SOURCE_DIR}/src/main.cpp)

add_library(orbit_core STATIC ${ORBIT_SOURCES})
target_include_directories(orbit_core PUBLIC ${CMAKE_SOURCE_DIR}/src)
target_link_libraries(orbit_core PUBLIC orbit_warnings)

if(EXISTS ${CMAKE_SOURCE_DIR}/src/main.cpp)
  add_executable(orbit src/main.cpp)
  target_link_libraries(orbit PRIVATE orbit_core)
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/tools/measure.cpp)
  add_executable(orbit_measure tools/measure.cpp)
  target_link_libraries(orbit_measure PRIVATE orbit_core)
endif()

enable_testing()
file(GLOB ORBIT_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tests/*.cpp)
add_executable(orbit_tests ${ORBIT_TEST_SOURCES})
target_link_libraries(orbit_tests PRIVATE orbit_core)
target_compile_definitions(orbit_tests PRIVATE ORBIT_SCENES_DIR="${CMAKE_SOURCE_DIR}/scenes")
add_test(NAME orbit_tests COMMAND orbit_tests)
