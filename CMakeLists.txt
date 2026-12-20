cmake_minimum_required(VERSION 3.28)

project(ProjetDrone LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(SFML 3 REQUIRED COMPONENTS Graphics Window System)

add_executable(ProjetDrone
    src/main.cpp
    src/Drone.cpp
)

target_include_directories(ProjetDrone PRIVATE include)

target_link_libraries(ProjetDrone PRIVATE
    SFML::Graphics
    SFML::Window
    SFML::System
)
