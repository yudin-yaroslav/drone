// BUG: NOT THREAD SAFE!!!
/*
Thread 8 (Thread 0x7fff916df180 (LWP 62460) "flight_computer"):

#0 ioctl () at ../sysdeps/unix/sysv/linux/aarch64/ioctl.S:26
#1 0x00007fff94cdf0f0 in SPI::transfernb(char*, char*, unsigned int) () from /usr/local/lib/librf24.so.1
#2 0x00007fff94cd81a8 in RF24::write(void const*, unsigned char, bool) () from /usr/local/lib/librf24.so.1
*/

#include "radio.hpp"
#include "utils.hpp"
#include <RF24.h>
#include <iostream>

namespace communication {

uint32_t RadioClient::current_timestamp_ms() {
	static const auto start = std::chrono::steady_clock::now();
	return static_cast<uint32_t>(
		std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
}

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel)
	: ce_pin(ce_pin), csn_pin(csn_pin), enabled(enabled), exception_channel(exception_channel) {
	if (!enabled) {
		cout << format_log("Radio disabled by configuration", LogLevel::Info, log_name) << endl;
		return;
	}

	if (!init()) {
		exception_channel.push(
			std::make_exception_ptr(std::runtime_error(format_log("Failed to initialize nRF24L01+", LogLevel::Error, log_name))));
		return;
	}

	cout << format_log("nRF24L01+ initialized successfully", LogLevel::Debug, log_name) << endl;
}

RadioClient::~RadioClient() = default;

bool RadioClient::init() {
	radio = std::make_unique<RF24>(ce_pin, csn_pin);

	if (!radio->begin()) {
		cout << format_log("Radio not responding. Check SPI wiring.", LogLevel::Warning, log_name) << endl;
		radio.reset();
		return false;
	}

	radio->setPALevel(RF24_PA_LOW);
	radio->setDataRate(RF24_1MBPS);
	radio->setRetries(5, 15);
	radio->enableDynamicPayloads();
	radio->enableAckPayload();
	radio->setAutoAck(true);
	radio->openWritingPipe(arduino_addr);
	radio->stopListening();

	return true;
}

void RadioClient::transmit(const void *data, size_t len, PacketType packet_type) {
	if (data == nullptr || len == 0) {
		cerr << format_log("Attempted to transmit empty/invalid packet data", LogLevel::Warning, log_name) << endl;
		return;
	}

	if (len > sizeof(Packet::payload)) {
		cerr << format_log("Packet payload exceeds 32-byte RF24 packet size", LogLevel::Warning, log_name) << endl;
		return;
	}

	Packet packet{};
	packet.header = PacketHeader{static_cast<uint8_t>(packet_type), current_timestamp_ms()};

	std::memcpy(packet.payload.data(), data, len);

	send_packet(packet);
}

void RadioClient::transmit(std::string_view message) {
	if (message.empty()) {
		cerr << format_log("Attempted to transmit empty string", LogLevel::Warning, log_name) << endl;
		return;
	}

	constexpr size_t chunk_size = sizeof(TextFragment::data);
	const size_t total_chunks = (message.size() + chunk_size - 1) / chunk_size;

	if (total_chunks > std::numeric_limits<uint8_t>::max()) {
		cerr << format_log("Text message too large to fragment with uint8_t fragment counter", LogLevel::Warning, log_name)
			 << endl;
		return;
	}

	const uint16_t id = next_message_id.fetch_add(1, std::memory_order_relaxed);
	const uint8_t total = static_cast<uint8_t>(total_chunks);

	bool all_sent = true;

	for (uint8_t i = 0; i < total; ++i) {
		TextFragment frag{};
		frag.message_id = id;
		frag.fragment = i;
		frag.fragments = total;

		const size_t offset = static_cast<size_t>(i) * chunk_size;
		const size_t len = std::min(chunk_size, message.size() - offset);

		std::memcpy(frag.data, message.data() + offset, len);

		Packet packet{};
		packet.header = PacketHeader{static_cast<uint8_t>(PacketType::text_fragment), current_timestamp_ms()};

		std::memcpy(packet.payload.data(), &frag, sizeof(frag));

		if (!send_packet(packet)) {
			all_sent = false;
			break;
		}
	}

	if (!all_sent)
		cerr << format_log("Text fragment transmission was incomplete", LogLevel::Warning, log_name) << endl;
}

bool RadioClient::send_packet(const Packet &packet) {
	if (!radio) {
		std::cerr << format_log("Radio object missing; cannot transmit", LogLevel::Error, log_name) << endl;
		return false;
	}

	std::vector<Packet> replies;
	bool ok = false;

	{
		std::lock_guard<std::mutex> lock(radio_mutex);

		ok = radio->write(&packet, sizeof(Packet));

		if (!ok) {
			std::cerr << format_log("TX failed", LogLevel::Warning, log_name) << endl;
		}

		while (radio->available()) {
			const uint8_t bytes = radio->getDynamicPayloadSize();

			if (bytes < sizeof(PacketHeader) || bytes > sizeof(Packet)) {
				std::cerr << format_log("Received malformed reply payload; flushing RX", LogLevel::Warning, log_name) << endl;
				radio->flush_rx();
				continue;
			}

			Packet reply{};
			radio->read(&reply, bytes);
			replies.push_back(reply);
		}
	}

	for (const Packet &reply : replies)
		handle_reply(reply);

	return ok;
}

void RadioClient::handle_reply(const Packet &reply) {
	switch (reply.header.type) {
	case PacketType::set_base_throttle:
	case PacketType::set_desired_tilt:
	case PacketType::set_outer_PID_coeffs:
	case PacketType::set_inner_PID_coeffs:
		if (pid_controller == nullptr) {
			cerr << format_log("Ignoring reply: no PID controller attached", LogLevel::Debug, log_name) << endl;
			return;
		}
		break;

	case PacketType::esc_arm:
	case PacketType::esc_calibrate:
	case PacketType::esc_power_off:
		if (esc_manager == nullptr) {
			cerr << format_log("Ignoring reply: no PWM manager attached", LogLevel::Debug, log_name) << endl;
			return;
		}
		break;

	default:
		break;
	}

	switch (reply.header.type) {
	case PacketType::set_base_throttle: {
		float throttle = read_payload<float>(reply);
		pid_controller->set_base_throttle(throttle);

		cout << format_log("Set base throttle to " + std::to_string(throttle), LogLevel::Info, log_name) << endl;
		break;
	}

	case PacketType::set_desired_tilt: {
		Eigen::Vector2d tilt = read_payload<Eigen::Vector2f>(reply).cast<double>();
		pid_controller->set_desired_tilt(tilt);

		cout << format_log("Set target tilt to (" + std::to_string(tilt.x()) + ", " + std::to_string(tilt.y()) + ")",
						   LogLevel::Info, log_name)
			 << endl;
		break;
	}

	case PacketType::set_outer_PID_coeffs: {
		std::array<float, 3> coeffs = read_payload<std::array<float, 3>>(reply);
		std::array<double, 3> double_coeffs{static_cast<double>(coeffs[0]), static_cast<double>(coeffs[1]),
											static_cast<double>(coeffs[2])};
		pid_controller->set_tilt_PID_coeffs(double_coeffs);

		cout << format_log("Set outer(tilt) PID coefficients to P=" + std::to_string(coeffs[0]) +
							   ", I=" + std::to_string(coeffs[1]) + ", D=" + std::to_string(coeffs[2]),
						   LogLevel::Info, log_name)
			 << endl;
		break;
	}

	case PacketType::set_inner_PID_coeffs: {
		std::array<float, 3> coeffs = read_payload<std::array<float, 3>>(reply);
		std::array<double, 3> double_coeffs{static_cast<double>(coeffs[0]), static_cast<double>(coeffs[1]),
											static_cast<double>(coeffs[2])};
		pid_controller->set_rate_PID_coeffs(double_coeffs);

		cout << format_log("Set inner(rate) PID coefficients to P=" + std::to_string(coeffs[0]) +
							   ", I=" + std::to_string(coeffs[1]) + ", D=" + std::to_string(coeffs[2]),
						   LogLevel::Info, log_name)
			 << endl;
		break;
	}

	case PacketType::abort_flight:
		exception_channel.push(std::make_exception_ptr(
			std::runtime_error(format_log("Flight aborted by remote controller", LogLevel::Error, log_name))));
		break;

	case PacketType::esc_arm: {
		int motor = read_payload<int>(reply);

		if (motor == 17)
			esc_manager->arm_all_async();
		else if (0 <= motor && motor <= 3)
			esc_manager->arm_async(motor);

		// cout << format_log(
		// 	motor == 17
		// 		? "Armed all ESCs"
		// 		: "Armed ESC " + std::to_string(motor),
		// 	LogLevel::Info,
		// 	log_name
		// ) << endl;
		break;
	}
	case PacketType::esc_calibrate: {
		int motor = read_payload<int>(reply);

		if (motor == 17)
			esc_manager->calibrate_all_async();
		else if (0 <= motor && motor <= 3)
			esc_manager->calibrate_async(motor);

		// cout << format_log(
		// 	motor == 17
		// 		? "Calibrating all ESCs"
		// 		: "Calibrating ESC " + std::to_string(motor),
		// 	LogLevel::Info,
		// 	log_name
		// ) << endl;
		break;
	}
	case PacketType::esc_power_off: {
		int motor = read_payload<int>(reply);

		if (motor == 17) {
			for (int i = 0; i < 4; i++) {
				esc_manager->disable_channel(i);
			}
		} else if (0 <= motor && motor <= 3)
			esc_manager->disable_channel(motor);

		cout << format_log(motor == 17 ? "Powered off all ESCs" : "Powered off ESC " + std::to_string(motor), LogLevel::Info,
						   log_name

						   )
			 << endl;
		break;
	}

	case PacketType::confirm_operation: {
		bool confirm_bit = read_payload<bool>(reply);
		if (confirm_bit) {
			esc_manager->confirm_operation();
		} else {
			cout << format_log("Confirm signal arrived, but with broken bits", LogLevel::Warning, log_name);
		}
		break;
	}

	case PacketType::set_pid_halted: {
		bool halted = read_payload<bool>(reply);
		pid_controller->set_halted(halted);
		cout << format_log(halted ? "PID controller halted" : "PID controller not halted", LogLevel::Info, log_name) << endl;

		break;
	}

	default:
		cout << format_log("Unknown reply packet type: " + std::to_string(reply.header.type), LogLevel::Warning, log_name)
			 << endl;
		break;
	}
}

} // namespace communication
