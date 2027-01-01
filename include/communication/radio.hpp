// nRF24l01
//
// See the documentation:
// https://nrf24.github.io/RF24/md_docs_2rpi__general.html

#pragma once

#include "transport.hpp"

class RF24;

namespace communication {

class RadioChannel : public TransportChannel {
  public:
	static constexpr std::string_view log_name = "RF24";

	RadioChannel(uint16_t ce_pin, uint16_t csn_pin, bool enabled, ExceptionChannel &exception_channel);
	~RadioChannel() override;

	void send(const Packet &packet) override;

  private:
	bool init();

	std::unique_ptr<RF24> radio;

	const uint8_t rpi_addr[5] = {'R', 'P', 'I', '0', '1'};
	const uint8_t arduino_addr[5] = {'A', 'R', 'D', '0', '1'};

	uint16_t ce_pin{};
	uint16_t csn_pin{};
	bool enabled{true};

	ExceptionChannel &exception_channel;
};

class TransportStreamBuf : public std::streambuf {
  public:
	TransportStreamBuf(std::streambuf *console_buf, TransportManager *transport_manager)
		: m_console_buf(console_buf), m_transport_manager(transport_manager) {}

	~TransportStreamBuf() override { sync(); }

  protected:
	int overflow(int ch) override {
		if (ch == traits_type::eof())
			return traits_type::not_eof(ch);

		m_console_buf->sputc(static_cast<char>(ch));

		m_buffer += static_cast<char>(ch);

		if (ch == '\n') {
			flush_line();
		}

		return ch;
	}

	int sync() override {
		if (m_console_buf) {
			m_console_buf->pubsync();
		}

		if (!m_buffer.empty()) {
			flush_line();
		}

		return 0;
	}

  private:
	void flush_line() {
		std::string message = strip_ansi(m_buffer);
		m_buffer.clear();

		if (m_transport_manager) {
			m_transport_manager->transmit(message);
		}
	}

	static std::string strip_ansi(std::string_view input) {
		std::string out;
		out.reserve(input.size());

		for (size_t i = 0; i < input.size();) {
			if (input[i] == '\x1B' && i + 1 < input.size() && input[i + 1] == '[') {

				i += 2;

				while (i < input.size()) {
					char c = input[i++];
					if (c >= '@' && c <= '~') {
						break;
					}
				}
			} else {
				out += input[i++];
			}
		}

		if (!out.empty() && out.back() == '\n')
			out.pop_back();

		return out;
	}

	std::streambuf *m_console_buf;
	TransportManager *m_transport_manager;
	std::string m_buffer;
};

} // namespace communication
