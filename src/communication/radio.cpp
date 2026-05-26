#include "radio.hpp"
#include <algorithm>
#include <iostream>

namespace communication {

RadioClient::RadioClient(uint16_t ce_pin, uint16_t csn_pin) {
	radio = new RF24(ce_pin, csn_pin);

	if (!radio->begin()) {
		throw std::runtime_error("Radio not responding. Check SPI wiring!");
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

		// write() blocks until ACK is received (if auto-ack is enabled)
		bool success = radio->write(byte_data + offset, chunk_size);

		if (!success) {
			throw std::runtime_error("TX failed (Receiver offline/out of range?)");
		}

		offset += chunk_size;
	}
}

} // namespace communication
