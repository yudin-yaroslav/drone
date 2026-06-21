// nRF24l01
//
// See the documentation:
// https://nrf24.github.io/RF24/md_docs_2rpi__general.html

#pragma once

#include <RF24.h>
#include <cstddef>
#include <cstdint>
#include <string>

namespace communication {

class RadioClient {
  public:
	static constexpr std::string log_name = "RF24";

	RadioClient(uint16_t ce_pin, uint16_t csn_pin, bool enabled = true);

	void send(const void *data, size_t len);

  private:
	RF24 *radio = nullptr;
	uint8_t address[6] = "NODE1";
};

} // namespace communication
