# out = build/flight_computer

cmake_minimum_required(VERSION 3.24)
project(flight_computer)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fmt REQUIRED)
find_package(PiPCA9685 REQUIRED CONFIG)

find_path(RF24_INCLUDE_DIR 
    NAMES RF24.h
    PATH_SUFFIXES RF24
    PATHS 
        /usr/include
        /usr/local/include
)

find_library(RF24_LIBRARY 
    NAMES rf24
    PATHS 
        /usr/lib
        /usr/local/lib
)

find_path(GPIOD_INCLUDE_DIR 
    NAMES gpiod.hpp
    PATHS 
        /usr/include
        /usr/local/include
)

find_library(GPIOD_LIBRARY 
    NAMES gpiodcxx
    PATHS 
        /usr/lib
        /usr/local/lib
)

add_executable(${PROJECT_NAME}
	src/telemetry/MPU6050.cpp
	src/telemetry/AK09911C.cpp
	src/telemetry/BMP180.cpp
	src/telemetry/NEO6M.cpp
	src/telemetry/ellipsoid_fitter.cpp
	src/telemetry/csv_logger.cpp
	# src/telemetry/optical_flow.cpp

	src/filters/madgwick.cpp
	# src/filters/kalman.cpp

	src/communication/network.cpp
	src/communication/radio.cpp
	src/communication/transport.cpp

	src/motors/pwm_manager.cpp
	src/motors/esc_controller.cpp
	# src/motors/camera_controller.cpp

    src/main.cpp
)

target_precompile_headers(${PROJECT_NAME} PRIVATE
	src/pch.hpp
	src/utils.hpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    src/hailo
	src/filters
	src/communication
	src/telemetry
	src/motors
	src
	${OpenCV_INCLUDE_DIRS}
	${RF24_INCLUDE_DIR}
	${GPIOD_INCLUDE_DIR}
)

target_link_libraries(${PROJECT_NAME}
	i2c
	${OpenCV_LIBS}
	${RF24_LIBRARY}
	${GPIOD_LIBRARY}
	Eigen3::Eigen
	fmt::fmt
	PiPCA9685::PiPCA9685
)

target_compile_definitions(${PROJECT_NAME} PRIVATE 
    PROJECT_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
)
