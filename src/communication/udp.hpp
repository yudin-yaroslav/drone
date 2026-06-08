#pragma once

#include <arpa/inet.h>
#include <cstddef>
#include <cstdint>
#include <string>

namespace communication {

class UDPClient {
  public:
	UDPClient(const char *ip_addr, uint16_t port);
	~UDPClient();

	void send(const void *data, size_t len);

  private:
	static constexpr std::string log_name = "UDP";

	int sock = -1;
	sockaddr_in addr{};
};

} // namespace communication
