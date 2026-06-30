// BUG: NOT THREAD SAFE!!!

#include "radio.hpp"
#include "utils.hpp"
#include <RF24.h>
#include <iostream>

namespace communication {

uint32_t RadioClient::current_timestamp_ms() {
	static const auto start = std::chrono::steady_clock::now();
	return static_cast<uint32_t>(
		std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::steady_clock::now() - start)
			.count());
}

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel)
	: ce_pin(ce_pin), csn_pin(csn_pin), enabled(enabled), exception_channel(exception_channel) {
	if (!enabled) {
		cout << format_log("Radio disabled by configuration", LogLevel::Info, log_name) << endl;
		return;
	}

	if (!init()) {
		exception_channel.push(std::make_exception_ptr(std::runtime_error(
			format_log("Failed to initialize nRF24L01+", LogLevel::Error, log_name))));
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
		cout << format_log("Attempted to transmit empty/invalid packet data", LogLevel::Warning, log_name) << endl;
		return;
	}

	if (len > sizeof(Packet::payload)) {
		cout << format_log("Packet payload exceeds 32-byte RF24 packet size", LogLevel::Warning, log_name) << endl;
		return;
	}

	Packet packet{};
	packet.header = PacketHeader{
		static_cast<uint8_t>(packet_type),
		current_timestamp_ms()
	};

	std::memcpy(packet.payload.data(), data, len);

	send_packet(packet);
}

void RadioClient::transmit(std::string_view message) {
	if (message.empty()) {
		cout << format_log("Attempted to transmit empty string", LogLevel::Warning, log_name) << endl;
		return;
	}

	constexpr size_t chunk_size = sizeof(TextFragment::data);
	const size_t total_chunks = (message.size() + chunk_size - 1) / chunk_size;

	if (total_chunks > std::numeric_limits<uint8_t>::max()) {
		cout << format_log("Text message too large to fragment with uint8_t fragment counter", LogLevel::Warning, log_name) << endl;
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
		packet.header = PacketHeader{
			static_cast<uint8_t>(PacketType::text_fragment),
			current_timestamp_ms()
		};

		std::memcpy(packet.payload.data(), &frag, sizeof(frag));

		if (!send_packet(packet)) {
			all_sent = false;
			break;
		}
	}

	if (!all_sent)
		cout << format_log("Text fragment transmission was incomplete", LogLevel::Warning, log_name) << endl;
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
	if (pid_controller == nullptr) {
		cout << format_log("Ignoring reply: no PID controller attached", LogLevel::Debug, log_name) << endl;
		return;
	}

	switch (reply.header.type) {
	case PacketType::set_base_throttle:
		pid_controller->set_base_throttle(read_payload<float>(reply));
		cout << format_log("Applied set_base_throttle reply", LogLevel::Debug, log_name) << endl;
		break;

	case PacketType::set_PID_coeffs:
		pid_controller->set_PID_coeffs(read_payload<std::array<float, 3>>(reply));
		cout << format_log("Applied set_PID_coeffs reply", LogLevel::Debug, log_name) << endl;
		break;

	case PacketType::set_target_tilt:
		pid_controller->set_target_tilt(read_payload<Vec2>(reply));
		cout << format_log("Applied set_target_tilt reply", LogLevel::Debug, log_name) << endl;
		break;

	default:
		cout << format_log("Unknown reply packet type: " + std::to_string(reply.header.type), LogLevel::Warning, log_name) << endl;
		break;
	}
}

} // namespace communication
