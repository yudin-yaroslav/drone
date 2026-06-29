// nRF24l01
//
// See the documentation:
// https://nrf24.github.io/RF24/md_docs_2rpi__general.html

#pragma once

#include "esc_controller.hpp"

class RF24;

namespace communication {

struct [[gnu::packed]] PacketHeader {
	uint8_t type;
	uint32_t timestamp;
};

static_assert(sizeof(PacketHeader) == 5);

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
	correction = 12,
	PID_coeffs = 13,
	PID_gains = 14,
	set_target_tilt = 112,
	set_base_throttle = 111,
	set_PID_coeffs = 113,
	abort_flight = 200
};

struct Packet {
	PacketHeader header;
	std::array<uint8_t, 32 - sizeof(PacketHeader)> payload{};
};

static_assert(sizeof(Packet) == 32);

class RadioClient {
  public:
	static constexpr std::string_view log_name = "RF24";

	RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled = true);
	~RadioClient();

	void attach_pid_controller(motors::ESCController *new_pid_controller) {
		pid_controller = new_pid_controller;
	}

	void send(const void *data, size_t len, PacketType packet_type);
	template <typename T> void send(const T &data, PacketType type) { send(&data, sizeof(T), type); }

	void handle_reply(const Packet &reply);

  private:
	std::unique_ptr<RF24> radio;
	motors::ESCController *pid_controller = nullptr;

	const uint8_t rpi_addr[5] = {'R', 'P', 'I', '0', '1'};
	const uint8_t arduino_addr[5] = {'A', 'R', 'D', '0', '1'};

	template <typename T> T read_payload(const Packet &packet) {
		T value;
		std::memcpy(&value, packet.payload.data(), sizeof(T));
		return value;
	}
};

} // namespace communication
