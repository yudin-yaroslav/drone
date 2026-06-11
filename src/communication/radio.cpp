#include "radio.hpp"
#include "utils.hpp"
#include <algorithm>
#include <iostream>

namespace communication {

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled) {
	if (!enabled)
		return;

	radio = new RF24(ce_pin, csn_pin);

	if (!radio->begin()) {
		log("Radio not responding. Check SPI wiring!", LogLevel::Warning, log_name);
		delete radio;
		radio = nullptr;
		return;
	}

	// RF24_PA_LOW indoors
	// RF24_PA_MAX for flight
	radio->setPALevel(RF24_PA_LOW);
	radio->setDataRate(RF24_1MBPS);

	radio->openWritingPipe(address);
	radio->stopListening();

	std::cout << "nRF24L01+ initialized successfully" << std::endl;
}

void RadioClient::send(const void *data, size_t len) {
	if (radio == nullptr || data == nullptr || len == 0)
		return;

	const uint8_t *byte_data = static_cast<const uint8_t *>(data);
	size_t offset = 0;

	while (offset < len) {
		size_t chunk_size = std::min(static_cast<size_t>(32), len - offset);

		bool success = radio->write(byte_data + offset, chunk_size);

		if (!success) {
			log("TX failed (Receiver offline/out of range?)", LogLevel::Warning, log_name);
			return;
		}

		offset += chunk_size;
	}
}

} // namespace communication
