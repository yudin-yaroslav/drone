// BUG: NOT THREAD SAFE!!!

#include "radio.hpp"
#include "utils.hpp"
#include <RF24.h>

namespace communication {

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel)
	: ce_pin(ce_pin), csn_pin(csn_pin), enabled(enabled), exception_channel(exception_channel), is_transmitting(false) {

	if (init()) {
		cout << format_log("nRF24L01+ initialized successfully", LogLevel::Debug, log_name) << endl;
	} else {
		exception_channel.push(
			std::make_exception_ptr(std::runtime_error(format_log("Failed to initialize nRF24L01+", LogLevel::Error, log_name))));
	}
}


RadioClient::~RadioClient() = default;

bool RadioClient::init() {
	if (!enabled)
		return false;

	radio = std::make_unique<RF24>(ce_pin, csn_pin);

	if (!radio->begin()) {
		cout << format_log("Radio not responding. Check SPI wiring!", LogLevel::Warning, log_name) << endl;
		radio.reset();
		return false;
	}

	radio->setPALevel(RF24_PA_LOW);
	radio->setDataRate(RF24_1MBPS);
	// radio->setRetries(5, 15);

	radio->enableDynamicPayloads();
	radio->enableAckPayload();
	radio->setAutoAck(true);

	radio->openWritingPipe(arduino_addr);
	radio->stopListening();

	is_transmitting = false;
	return true;
}

void RadioClient::send(const void *data, size_t len, PacketType packet_type) {
	if (data == nullptr || len == 0) return;
	if (len > sizeof(Packet::payload)) return;

	static const auto start = std::chrono::steady_clock::now();
	auto duration = std::chrono::steady_clock::now() - start;
	uint32_t timestamp = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());

	Packet packet{};
	packet.header = PacketHeader{packet_type, timestamp};
	std::memcpy(packet.payload.data(), data, len);

	if (tx_queue.size() > 20) {
		tx_queue.pop(); 
	}
	tx_queue.push(packet);
}

void RadioClient::send(std::string_view message) {
	static uint16_t next_message_id = 0;

	constexpr size_t chunk_size = sizeof(TextFragment::data);

	uint16_t id = next_message_id++;
	uint8_t total = (message.size() + chunk_size - 1) / chunk_size;

	for (uint8_t i = 0; i < total; ++i) {
		TextFragment frag{};

		frag.message_id = id;
		frag.fragment = i;
		frag.fragments = total;

		size_t offset = i * chunk_size;
		size_t len = std::min(chunk_size, message.size() - offset);

		std::memcpy(frag.data, message.data() + offset, len);

		send(&frag, sizeof(frag), PacketType::text_fragment);
	}
}

void RadioClient::update() {
	if (!enabled) return;

	// Throttled non-blocking re-initialization if the radio goes missing (prevents loop stalling)
	if (!radio) {
		static auto last_reconnect = std::chrono::steady_clock::now();
		auto now = std::chrono::steady_clock::now();
		if (now - last_reconnect > std::chrono::seconds(1)) {
			last_reconnect = now;
			cout << format_log("Radio missing, attempting non-blocking init", LogLevel::Warning, log_name) << endl;
			init();
		}
		return;
	}

	// Poll hardware status flags instantly via SPI (Non-blocking)
	bool tx_ok = false;
	bool tx_fail = false;
	bool rx_ready = false;
	radio->whatHappened(tx_ok, tx_fail, rx_ready);

	if (tx_ok) {
		is_transmitting = false;
	}

	if (tx_fail) {
		is_transmitting = false;
		radio->flush_tx(); // Evict jammed packets from the hardware FIFO immediately
		cout << format_log("TX failed (Receiver offline or out of range)", LogLevel::Warning, log_name) << endl;
	}

	// Read incoming packets or ACK payloads
	if (rx_ready || radio->available()) {
		uint8_t pipe = 0;
		while (radio->available(&pipe)) {
			std::array<uint8_t, 32> raw{};
			radio->read(raw.data(), raw.size());

			Packet reply{};
			std::memcpy(&reply.header, raw.data(), sizeof(PacketHeader));
			std::memcpy(reply.payload.data(), raw.data() + sizeof(PacketHeader), 32 - sizeof(PacketHeader));

			handle_reply(reply);
		}
	}

	// If hardware is free and data is ready, trigger the next non-blocking transfer
	if (!is_transmitting && !tx_queue.empty()) {
		Packet packet = tx_queue.front();
		tx_queue.pop();

		// startWrite loads the hardware FIFO and commands transmission without waiting for an ACK response
		radio->startWrite(&packet, sizeof(packet), false);
		is_transmitting = true;
	}
}

void RadioClient::handle_reply(const Packet &reply) {
	if (pid_controller == nullptr) return;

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
