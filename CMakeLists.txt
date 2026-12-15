cmake_minimum_required(VERSION 3.20)
project(plc_server VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find required packages
find_package(Boost 1.70 REQUIRED COMPONENTS system)
find_package(Threads REQUIRED)

# Main executable
add_executable(plc_server
    src/main.cpp
    src/server.cpp
    src/protocol.cpp
    src/registers.cpp
    src/session.cpp
    src/config.cpp
    src/logger.cpp
    src/plc_simulator.cpp
)

target_include_directories(plc_server PRIVATE include)
target_link_libraries(plc_server PRIVATE
    Boost::system
    Threads::Threads
)

# Install
install(TARGETS plc_server RUNTIME DESTINATION bin)
