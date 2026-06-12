#include "udp.hpp"
#include "utils.hpp"
#include <stdexcept>
#include <unistd.h>

namespace communication {

UDPClient::UDPClient(const char *ip_addr, uint16_t port, bool send_loopback) {
	sock = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock < 0) {
		log("TXSocket creation failed", LogLevel::Warning, log_name);
		return;
	}

	addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	inet_pton(AF_INET, ip_addr, &addr.sin_addr);

	if (send_loopback) {
		loopback_addr = {};
		loopback_addr.sin_family = AF_INET;
		loopback_addr.sin_port = htons(port);
		inet_pton(AF_INET, "127.0.0.1", &loopback_addr.sin_addr);
	}
}

UDPClient::~UDPClient() {
	if (sock >= 0) {
		close(sock);
	}
}

void UDPClient::send(const void *data, size_t size) {
	if (sock < 0 || data == nullptr || size == 0)
		return;

	sendto(sock, data, size, 0, (sockaddr *)&addr, sizeof(addr));

	if (send_loopback) {
		sendto(sock, data, size, 0, reinterpret_cast<sockaddr *>(&loopback_addr), sizeof(loopback_addr));
	}
}

} // namespace communication
