#include "udp.hpp"
#include <iostream>

using namespace std::chrono;

namespace udp {

UDP::UDP(uint16_t port) {
	sock = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock < 0) {
		perror("socket");
		return;
	}

	addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);
	inet_pton(AF_INET, "239.255.0.1", &addr.sin_addr);
}

void UDP::send(const char* text, size_t len) {
	if (sock < 0 || text == nullptr || len == 0)
		return;

    const ssize_t sent = ::sendto(sock, text, len, 0,
                                  (sockaddr*)&addr, sizeof(addr));
	std::cout << text << std::endl;

    if (sent < 0) {
        perror("sendto");
		return;
    }
}

}
