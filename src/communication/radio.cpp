// BUG: NOT THREAD SAFE!!!

#include "radio.hpp"
#include "utils.hpp"
#include <RF24.h>

namespace communication {

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled) {
	if (!enabled)
		return;

	radio = std::make_unique<RF24>(ce_pin, csn_pin);

	if (!radio->begin()) {
		cout << format_log("Radio not responding. Check SPI wiring!", LogLevel::Warning, log_name) << endl;
		radio.reset();
		return;
	}

	radio->setPALevel(RF24_PA_LOW);
	radio->setDataRate(RF24_1MBPS);

	radio->enableDynamicPayloads();
	radio->enableAckPayload();
	radio->setAutoAck(true);

	radio->openWritingPipe(arduino_addr);
	radio->openReadingPipe(1, rpi_addr);

	radio->stopListening();

	cout << format_log("nRF24L01+ initialized successfully", LogLevel::Debug, log_name) << endl;
}

RadioClient::~RadioClient() = default;

void RadioClient::send(const void *data, size_t len, PacketType packet_type) {
	if (radio == nullptr || data == nullptr || len == 0) {
		return;
	}

	const uint8_t *byte_data = static_cast<const uint8_t *>(data);

	std::array<uint8_t, 32> packet{};
	size_t packet_len = len;

	static const auto start = std::chrono::steady_clock::now();
	auto duration = std::chrono::steady_clock::now() - start;
	uint32_t timestamp = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
	PacketHeader header{packet_type, timestamp};

	if (len + sizeof(header) > packet.size()) {
		cout << format_log("Payload is too large for PacketType::" + std::to_string(packet_type), LogLevel::Warning, log_name)
			 << endl;
		return;
	}

	std::memcpy(packet.data(), &header, sizeof(header));
	std::memcpy(packet.data() + sizeof(header), byte_data, len);
	packet_len = len + sizeof(header);

	bool success = radio->write(packet.data(), packet_len);
	if (!success) {
		cout << format_log("TX failed (Receiver offline/out of range?)", LogLevel::Warning, log_name) << endl;
		return;
	}

	uint8_t pipe = 0;
	if (radio->available(&pipe)) {
		std::array<uint8_t, 32> raw{};
		radio->read(raw.data(), raw.size());

		Packet reply{};
		std::memcpy(&reply.header, raw.data(), sizeof(PacketHeader));
		std::memcpy(reply.payload.data(), raw.data() + sizeof(PacketHeader), 32 - sizeof(PacketHeader));

		handle_reply(reply);
	}
}

void RadioClient::handle_reply(const Packet &reply) {
	if (pid_controller == nullptr) {
		cout << format_log("Payload received, but no PID controller attached to handle it", LogLevel::Warning, log_name) << endl;
		return;
	}

	switch (reply.header.type) {
	case PacketType::set_base_throttle:
		pid_controller->set_base_throttle(read_payload<float>(reply));
		break;

	case PacketType::set_PID_coeffs:
		pid_controller->set_PID_coeffs(read_payload<std::array<float, 3>>(reply));
		break;
	case PacketType::set_target_tilt:
		pid_controller->set_target_tilt(read_payload<Vec2>(reply));
		break;
	}
}

} // namespace communication
