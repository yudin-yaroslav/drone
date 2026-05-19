cmake_minimum_required(VERSION 3.24)
project(main)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(${PROJECT_NAME}
	src/telemetry/sensor.cpp
	src/telemetry/BMP180.cpp
	src/telemetry/MPU6050.cpp
	src/telemetry/AK09911C.cpp
	src/telemetry/NEO6M.cpp
	src/filters/madgwick.cpp
	src/filters/kalman.cpp
	src/communication/udp.cpp
	src/motors/pid.cpp
	src/motors/esc.cpp
    src/main.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE
    src/hailo
	src/filters
	src/communication
	src/telemetry
	src/motors
)

find_package(Eigen3 REQUIRED)

target_link_libraries(${PROJECT_NAME}
	i2c
	Eigen3::Eigen
)

