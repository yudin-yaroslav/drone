# out = build/flight_computer

cmake_minimum_required(VERSION 3.24)

project(flight_computer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Dependencies
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(PiPCA9685 REQUIRED CONFIG)

find_path(RF24_INCLUDE_DIR
    NAMES RF24.h
    PATH_SUFFIXES RF24
    PATHS /usr/include /usr/local/include
    REQUIRED
)

find_library(RF24_LIBRARY
    NAMES rf24
    PATHS /usr/lib /usr/local/lib
    REQUIRED
)

find_path(GPIOD_INCLUDE_DIR
    NAMES gpiod.hpp
    PATHS /usr/include /usr/local/include
    REQUIRED
)

find_library(GPIOD_LIBRARY
    NAMES gpiodcxx
    PATHS /usr/lib /usr/local/lib
    REQUIRED
)

# Automatically collect source files
file(GLOB_RECURSE SOURCES CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp"
)

# Executable
add_executable(${PROJECT_NAME} ${SOURCES})

# Precompiled headers
target_precompile_headers(${PROJECT_NAME} PRIVATE
    include/pch.hpp
)

# Include directories
target_include_directories(${PROJECT_NAME} PRIVATE
    include
    include/communication
    include/filters
    include/misc
    include/motors
    include/sensors
    src
    ${OpenCV_INCLUDE_DIRS}
    ${RF24_INCLUDE_DIR}
    ${GPIOD_INCLUDE_DIR}
)

# Linking
target_link_libraries(${PROJECT_NAME} PRIVATE
    i2c
    ${OpenCV_LIBS}
    ${RF24_LIBRARY}
    ${GPIOD_LIBRARY}
    Eigen3::Eigen
    fmt::fmt
    PiPCA9685::PiPCA9685
)

# Compile definitions
target_compile_definitions(${PROJECT_NAME} PRIVATE
    PROJECT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)

