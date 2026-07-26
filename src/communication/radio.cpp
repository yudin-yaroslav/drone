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

RadioChannel::RadioChannel(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel)
	: ce_pin(ce_pin), csn_pin(csn_pin), enabled(enabled), exception_channel(exception_channel) {
	if (!enabled) {
		cout << format_log("Radio disabled by configuration", LogLevel::Debug, log_name) << endl;
		return;
	}

	if (!init()) {
		exception_channel.push(
			std::make_exception_ptr(std::runtime_error(format_log("Failed to initialize nRF24L01+", LogLevel::Error, log_name))));
		return;
	}

	cout << format_log("nRF24L01+ initialized successfully", LogLevel::Debug, log_name) << endl;
}

RadioChannel::~RadioChannel() = default;

bool RadioChannel::init() {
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

void RadioChannel::send(const Packet &packet) {
	if (!radio) {
		std::cerr << format_log("Radio object missing; cannot transmit", LogLevel::Error, log_name) << endl;
	}

	std::vector<Packet> replies;
	bool ok = false;

	constexpr uint32_t tx_timeout_ms = 50;

	ok = radio->write(&packet, sizeof(Packet));

	if (!ok) {
		std::cerr << format_log("TX failed", LogLevel::Warning, log_name) << endl;
	}

	while (radio->available()) {
		const uint8_t bytes = radio->getDynamicPayloadSize();

		if (bytes < sizeof(PacketHeader) || bytes > sizeof(Packet)) {
			cerr << format_log("Received malformed reply payload; flushing RX", LogLevel::Warning, log_name) << endl;
			radio->flush_rx();
			continue;
		}

		Packet reply{};
		radio->read(&reply, bytes);
		replies.push_back(reply);
	}

	for (const Packet &reply : replies)
		transport_manager->handle_reply(reply);
}

} // namespace communication
