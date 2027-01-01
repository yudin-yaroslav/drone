#pragma once

#include "esc_controller.hpp"
#include "protocol.hpp"

namespace communication {

class TransportManager;

class TransportChannel {
	friend class TransportManager;

  public:
	static constexpr std::string_view log_name = "Transport Channel";

	virtual ~TransportChannel() = default;
	virtual void send(const Packet &packet) = 0;

  protected:
	TransportManager *transport_manager = nullptr;
};

class TransportManager {
  public:
	static constexpr std::string_view log_name = "Transport Manager";

	TransportManager(ExceptionChannel &exception_channel) : exception_channel(exception_channel) {};

	void add_transport_channel(TransportChannel *new_transport_channel) {
		new_transport_channel->transport_manager = this;
		transport_channels.push_back(new_transport_channel);
	}
	void set_pid_controller(motors::ESCController *new_pid_controller) { pid_controller = new_pid_controller; }
	void set_esc_manager(motors::ESCManager *new_esc_manager) { esc_manager = new_esc_manager; }

	void handle_reply(const Packet &reply);

	void transmit(const void *data, size_t len, PacketType packet_type);
	void transmit(std::string_view message);
	template <typename T> void transmit(const T &data, PacketType type) { transmit(&data, sizeof(T), type); }

  private:
	std::vector<TransportChannel *> transport_channels;
	motors::ESCController *pid_controller = nullptr;
	motors::ESCManager *esc_manager = nullptr;

	void send(const Packet &packet) {
		for (auto transport_channel : transport_channels) {
			transport_channel->send(packet);
		}
	}

	template <typename T> T read_payload(const Packet &packet) {
		T value{};
		std::memcpy(&value, packet.payload.data(), sizeof(T));
		return value;
	}

	static uint32_t current_timestamp_ms() {
		static const auto start = std::chrono::steady_clock::now();
		return static_cast<uint32_t>(
			std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count());
	}

	std::deque<uint32_t> id_queue;

	std::atomic<uint16_t> next_message_id{0};
	std::atomic<uint16_t> next_packet_id{0};
	ExceptionChannel &exception_channel;
};

} // namespace communication
