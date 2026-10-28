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
add_library(orbit::orbit ALIAS orbit_core)
set_target_properties(orbit_core PROPERTIES OUTPUT_NAME orbit EXPORT_NAME orbit)
# Headers are used as "world.h" inside the library; installed, they live in include/orbit/.
target_include_directories(orbit_core PUBLIC $<BUILD_INTERFACE:${CMAKE_SOURCE_DIR}/src> $<INSTALL_INTERFACE:include> $<INSTALL_INTERFACE:include/orbit>)
target_link_libraries(orbit_core PUBLIC $<BUILD_INTERFACE:orbit_warnings>)

if(EXISTS ${CMAKE_SOURCE_DIR}/src/main.cpp)
  add_executable(orbit src/main.cpp)
  target_link_libraries(orbit PRIVATE orbit_core)
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/tools/measure.cpp)
  add_executable(orbit_measure tools/measure.cpp)
  target_link_libraries(orbit_measure PRIVATE orbit_core)
endif()

if(EXISTS ${CMAKE_SOURCE_DIR}/tools/bench.cpp)
  add_executable(orbit_bench tools/bench.cpp)
  target_link_libraries(orbit_bench PRIVATE orbit_core)
endif()

option(ORBIT_BUILD_EXAMPLES "Build the programs in examples/" ON)
if(ORBIT_BUILD_EXAMPLES)
  file(GLOB ORBIT_EXAMPLE_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/examples/*.cpp)
  foreach(example_source ${ORBIT_EXAMPLE_SOURCES})
    get_filename_component(example_name ${example_source} NAME_WE)
    add_executable(example_${example_name} ${example_source})
    target_link_libraries(example_${example_name} PRIVATE orbit_core)
    target_compile_definitions(example_${example_name} PRIVATE ORBIT_SCENES_DIR="${CMAKE_SOURCE_DIR}/scenes")
    add_test(NAME example_${example_name} COMMAND example_${example_name})
  endforeach()
endif()

enable_testing()
file(GLOB ORBIT_TEST_SOURCES CONFIGURE_DEPENDS ${CMAKE_SOURCE_DIR}/tests/*.cpp)
add_executable(orbit_tests ${ORBIT_TEST_SOURCES})
target_link_libraries(orbit_tests PRIVATE orbit_core)
target_compile_definitions(orbit_tests PRIVATE ORBIT_SCENES_DIR="${CMAKE_SOURCE_DIR}/scenes")
add_test(NAME orbit_tests COMMAND orbit_tests)
if(TARGET orbit_bench)
  add_test(NAME orbit_bench_quick COMMAND orbit_bench all --quick)  # every benchmark must at least run
endif()

# ---- install: `cmake --install build --prefix DIR` ----------------------------------------
# Consumers then use find_package(orbit CONFIG REQUIRED) and link orbit::orbit, and include
# <orbit/orbit.h> (or <world.h> and friends, which the installed include path also exposes).
include(GNUInstallDirs)
install(TARGETS orbit_core EXPORT orbitTargets ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY src/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/orbit FILES_MATCHING PATTERN "*.h" PATTERN "main.cpp" EXCLUDE)
install(TARGETS orbit RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(EXPORT orbitTargets NAMESPACE orbit:: DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/orbit)
file(WRITE ${CMAKE_BINARY_DIR}/orbitConfig.cmake "include(\"\${CMAKE_CURRENT_LIST_DIR}/orbitTargets.cmake\")\n")
install(FILES ${CMAKE_BINARY_DIR}/orbitConfig.cmake DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/orbit)
