#include "transport.hpp"
#include <algorithm>

namespace communication {

void TransportManager::handle_reply(const Packet &reply) {
	if (std::find(id_queue.begin(), id_queue.end(), reply.header.id) != id_queue.end()) {
		cerr << format_log("Duplicate ID, dropping the packet", LogLevel::Debug, log_name) << endl;
		return;
	}

	id_queue.push_back(reply.header.id);

	static constexpr size_t maximum_ids = 50;
	if (id_queue.size() > maximum_ids) {
		id_queue.pop_front();
	}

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
		exception_channel.push(std::make_exception_ptr(NormalShutdown{}));
		break;

	case PacketType::esc_arm: {
		int motor = read_payload<int>(reply);

		if (motor == 17)
			esc_manager->arm_all_async();
		else if (0 <= motor && motor <= 3)
			esc_manager->arm_async(motor);
		break;
	}
	case PacketType::esc_calibrate: {
		int motor = read_payload<int>(reply);

		if (motor == 17)
			esc_manager->calibrate_all_async();
		else if (0 <= motor && motor <= 3)
			esc_manager->calibrate_async(motor);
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
						   log_name)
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
		cout << format_log(halted ? "PID controller halted" : "PID controller unhalted", LogLevel::Info, log_name) << endl;

		break;
	}

	default:
		cerr << format_log("Unknown reply packet type: " + std::to_string(reply.header.type), LogLevel::Warning, log_name)
			 << endl;
		break;
	}
}

void TransportManager::transmit(const void *data, size_t len, PacketType packet_type) {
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
	packet.header.id = next_packet_id.fetch_add(1, std::memory_order_relaxed);

	std::memcpy(packet.payload.data(), data, len);

	send(packet);
}

void TransportManager::transmit(std::string_view message) {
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
		packet.header.id = next_packet_id.fetch_add(1, std::memory_order_relaxed);

		std::memcpy(packet.payload.data(), &frag, sizeof(frag));

		send(packet);
	}
}

} // namespace communication
