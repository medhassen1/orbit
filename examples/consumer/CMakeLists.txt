# A separate project that uses an installed Orbit:
#   cmake --install build --prefix /some/prefix
#   cmake -S examples/consumer -B consumer-build -DCMAKE_PREFIX_PATH=/some/prefix
cmake_minimum_required(VERSION 3.14)
project(orbit_consumer CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(orbit CONFIG REQUIRED)
add_executable(consumer main.cpp)
target_link_libraries(consumer PRIVATE orbit::orbit)
