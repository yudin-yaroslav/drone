#include "udp.hpp"
#include <stdexcept>
#include <unistd.h>
#include "utils.hpp"

namespace communication {

UDPClient::UDPClient(const char *ip_addr, uint16_t port) {
	sock = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock < 0) {
		log("TXSocket creation failed", LogLevel::Warning, log_name);
		return;
	}

	addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	inet_pton(AF_INET, ip_addr, &addr.sin_addr);
}

UDPClient::~UDPClient() {
	if (sock >= 0) {
		close(sock);
	}
}

void UDPClient::send(const void *data, size_t len) {
	if (sock < 0 || data == nullptr || len == 0)
		return;

	sendto(sock, data, len, 0, (sockaddr *)&addr, sizeof(addr));
}

} // namespace communication
