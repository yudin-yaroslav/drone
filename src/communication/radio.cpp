// BUG: NOT THREAD SAFE!!!

#include "radio.hpp"
#include "utils.hpp"
#include <RF24.h>

namespace communication {

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel)
	: ce_pin(ce_pin), csn_pin(csn_pin), enabled(enabled), exception_channel(exception_channel) {

	if (init()) {
		cout << format_log("nRF24L01+ initialized successfully", LogLevel::Debug, log_name) << endl;
	} else {
		exception_channel.push(
			std::make_exception_ptr(std::runtime_error(format_log("Failed to initialize nRF24L01+", LogLevel::Error, log_name))));
	}
	worker = std::jthread(&RadioClient::loop, this);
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

	radio->enableDynamicPayloads();
	radio->enableAckPayload();
	radio->setAutoAck(true);

	radio->openWritingPipe(arduino_addr);
	radio->openReadingPipe(1, rpi_addr);

	radio->stopListening();

	return true;
}

void RadioClient::send(const void *data, size_t len, PacketType packet_type) {
	if (radio == nullptr || data == nullptr || len == 0) {
		return;
	}

	if (len > sizeof(Packet::payload)) {
		cout << format_log("Payload is too large for PacketType::" + std::to_string(packet_type), LogLevel::Warning, log_name)
			 << endl;
		return;
	}

	static const auto start = std::chrono::steady_clock::now();
	auto duration = std::chrono::steady_clock::now() - start;
	uint32_t timestamp = static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());

	Packet packet{};
	packet.header = PacketHeader{packet_type, timestamp};
	std::memcpy(packet.payload.data(), data, len);

	{
		std::lock_guard<std::mutex> lock(queue_mutex);
		tx_queue.push(packet);
	}
	queue_cv.notify_one();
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

void RadioClient::loop(std::stop_token st) {
	while (!st.stop_requested()) {
		Packet packet{};

		{
			std::unique_lock<std::mutex> lock(queue_mutex);
			queue_cv.wait(lock, [&] { return st.stop_requested() || !tx_queue.empty(); });

			if (st.stop_requested()) {
				break;
			}

			packet = tx_queue.front();
			tx_queue.pop();
		}

		if (!radio) {
			if (!init()) {
				continue;
			}
		}

		bool success = radio->write(&packet, sizeof(packet));
		if (!success) {
			cout << format_log("TX failed (Receiver offline/out of range?)", LogLevel::Warning, log_name) << endl;
			continue;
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
