#pragma once

#include <arpa/inet.h>
#include <cstdint>
#include <string_view>

#include "transport.hpp"

namespace communication {

class NetworkChannel : public TransportChannel {
  public:
	NetworkChannel(const char *ip_addr, uint16_t port, bool enable_loopback = false);
	~NetworkChannel() override;

	void send(const Packet &packet) override;

  private:
	static constexpr std::string_view log_name = "UDP";

	int sock{-1};

	sockaddr_in addr{};
	sockaddr_in loopback_addr{};

	bool send_loopback_enabled{false};

	std::atomic<bool> running{false};
	std::thread receiver_thread;

	void send_bytes(const void *data, size_t len, const sockaddr_in &target);
	void receive_loop();
};

} // namespace communication
