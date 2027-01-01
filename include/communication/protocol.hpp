#pragma once

namespace communication {

struct [[gnu::packed]] PacketHeader {
	uint8_t type;
	uint32_t timestamp;
	uint32_t id;
};

static_assert(sizeof(PacketHeader) == 9);

enum PacketType : uint8_t {
	orientation = 0,
	position = 1,
	location_gps = 2,
	location_optical = 3,
	altitude_barometer = 4,
	angular_velocity_gyro = 5,
	acceleration_accel = 6,
	flux = 7,
	temperature = 8,
	pressure = 9,
	motor_throttles = 10,
	base_throttle = 11,
	desired_tilt = 12,
	desired_rate = 13,
	outer_PID_coeffs = 14,
	inner_PID_coeffs = 15,
	set_base_throttle = 111,
	set_desired_tilt = 112,
	set_outer_PID_coeffs = 114,
	set_inner_PID_coeffs = 115,
	esc_arm = 150,
	esc_calibrate = 151,
	esc_power_off = 152,
	set_pid_halted = 153,
	abort_flight = 200,
	text_fragment = 100,
	confirm_operation = 101,
};

struct Packet {
	PacketHeader header;
	std::array<uint8_t, 32 - sizeof(PacketHeader)> payload{};
};

static_assert(sizeof(Packet) == 32);

struct [[gnu::packed]] TextFragment {
	uint16_t message_id;
	uint8_t fragment;
	uint8_t fragments;
	char data[19];
};

} // namespace communication
