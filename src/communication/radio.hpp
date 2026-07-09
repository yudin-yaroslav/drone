// nRF24l01
//
// See the documentation:
// https://nrf24.github.io/RF24/md_docs_2rpi__general.html

#pragma once

#include "esc_controller.hpp"
#include "pwm_manager.hpp"
#include <condition_variable>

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
	desired_tilt = 12,
	desired_rate = 13,
	outer_PID_coeffs = 14,
	inner_PID_coeffs = 15,
	PID_gains = 14,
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
	char data[23];
};

class RadioClient {
  public:
	static constexpr std::string_view log_name = "RF24";

	RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel);
	~RadioClient();

	void attach_pid_controller(motors::ESCController *new_pid_controller) { pid_controller = new_pid_controller; }
	void attach_esc_manager(motors::ESCManager *new_esc_manager) { esc_manager = new_esc_manager; }

	void transmit(const void *data, size_t len, PacketType packet_type);
	void transmit(std::string_view message);
	template <typename T> void transmit(const T &data, PacketType type) { transmit(&data, sizeof(T), type); }

  private:
	bool init();
	bool send_packet(const Packet &packet);
	void handle_reply(const Packet &reply);

	static uint32_t current_timestamp_ms();

	template <typename T> T read_payload(const Packet &packet) {
		T value{};
		std::memcpy(&value, packet.payload.data(), sizeof(T));
		return value;
	}

	std::unique_ptr<RF24> radio;
	motors::ESCController *pid_controller = nullptr;
	motors::ESCManager *esc_manager = nullptr;

	const uint8_t rpi_addr[5] = {'R', 'P', 'I', '0', '1'};
	const uint8_t arduino_addr[5] = {'A', 'R', 'D', '0', '1'};

	uint16_t ce_pin{};
	uint16_t csn_pin{};
	bool enabled{true};

	std::atomic<uint16_t> next_message_id{0};

	std::mutex radio_mutex;
	mutable std::mutex log_mutex;

	ExceptionChannel &exception_channel;
};

class RadioStreamBuf : public std::streambuf {
  public:
	RadioStreamBuf(std::streambuf *console_buf, RadioClient *radio) : m_console_buf(console_buf), m_radio(radio) {}

	~RadioStreamBuf() override { sync(); }

  protected:
	int overflow(int ch) override {
		if (ch == traits_type::eof())
			return traits_type::not_eof(ch);

		m_console_buf->sputc(static_cast<char>(ch));

		m_buffer += static_cast<char>(ch);

		if (ch == '\n') {
			flush_line();
		}

		return ch;
	}

	int sync() override {
		if (m_console_buf) {
			m_console_buf->pubsync();
		}

		if (!m_buffer.empty()) {
			flush_line();
		}

		return 0;
	}

  private:
	void flush_line() {
		std::string message = strip_ansi(m_buffer);
		m_buffer.clear();

		if (m_radio) {
			m_radio->transmit(message);
		}
	}

	static std::string strip_ansi(std::string_view input) {
		std::string out;
		out.reserve(input.size());

		for (size_t i = 0; i < input.size();) {
			if (input[i] == '\x1B' && i + 1 < input.size() && input[i + 1] == '[') {

				i += 2;

				while (i < input.size()) {
					char c = input[i++];
					if (c >= '@' && c <= '~') {
						break;
					}
				}
			} else {
				out += input[i++];
			}
		}

		if (!out.empty() && out.back() == '\n')
			out.pop_back();

		return out;
	}

	std::streambuf *m_console_buf;
	RadioClient *m_radio;
	std::string m_buffer;
};

} // namespace communication
