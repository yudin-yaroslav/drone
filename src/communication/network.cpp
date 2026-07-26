#include "network.hpp"
#include "utils.hpp"
#include <cstring>

namespace communication {

NetworkChannel::NetworkChannel(const char *ip_addr, uint16_t port, bool enable_loopback)
	: send_loopback_enabled(enable_loopback) {
	sock = socket(AF_INET, SOCK_DGRAM, 0);
	if (sock < 0) {
		cout << format_log("TX socket creation failed", LogLevel::Warning, log_name) << endl;
		return;
	}

	addr = {};
	addr.sin_family = AF_INET;
	addr.sin_port = htons(port);

	if (inet_pton(AF_INET, ip_addr, &addr.sin_addr) != 1) {
		cout << format_log("Invalid IPv4 address", LogLevel::Warning, log_name) << endl;
		close(sock);
		sock = -1;
		return;
	}

	if (send_loopback_enabled) {
		loopback_addr = {};
		loopback_addr.sin_family = AF_INET;
		loopback_addr.sin_port = htons(port);

		if (inet_pton(AF_INET, "127.0.0.1", &loopback_addr.sin_addr) != 1) {
			cout << format_log("Failed to configure loopback address", LogLevel::Warning, log_name) << endl;
			close(sock);
			sock = -1;
			return;
		}
	}

	sockaddr_in local{};
	local.sin_family = AF_INET;
	local.sin_addr.s_addr = htonl(INADDR_ANY);
	local.sin_port = htons(port);
	
	if (bind(sock, reinterpret_cast<sockaddr*>(&local), sizeof(local)) < 0) {
		perror("bind");
		close(sock);
		sock = -1;
		return;
	}

	running = true;
	receiver_thread = std::thread(&NetworkChannel::receive_loop, this);
}

NetworkChannel::~NetworkChannel() {
	running = false;

	shutdown(sock, SHUT_RDWR);
	close(sock);

	if (receiver_thread.joinable()) {
		receiver_thread.join();
	}
}

void NetworkChannel::send_bytes(const void *data, size_t len, const sockaddr_in &target) {
	if (sock < 0 || data == nullptr || len == 0) {
		return;
	}

	const ssize_t sent = sendto(sock, data, len, 0, reinterpret_cast<const sockaddr *>(&target), sizeof(target));
	if (sent < 0 || static_cast<size_t>(sent) != len) {
		cerr << format_log("UDP send failed", LogLevel::Warning, log_name) << endl;
	}
}

void NetworkChannel::send(const Packet &packet) {
	send_bytes(&packet, sizeof(Packet), addr);

	if (send_loopback_enabled) {
		send_bytes(&packet, sizeof(Packet), loopback_addr);
	}
}

void NetworkChannel::receive_loop() {
	std::array<std::byte, sizeof(Packet)> buffer{};

	while (running) {
		sockaddr_in from{};
		socklen_t from_len = sizeof(from);

		const ssize_t received = recvfrom(sock, buffer.data(), buffer.size(), 0, reinterpret_cast<sockaddr *>(&from), &from_len);

		if (!running) {
			break;
		}

		if (received < 0) {
			if (errno == EINTR) {
				continue;
			}
			continue;
		}

		if (static_cast<size_t>(received) != sizeof(Packet)) {
			continue;
		}

		Packet packet{};
		std::memcpy(&packet, buffer.data(), sizeof(Packet));

		if (transport_manager != nullptr) {
			transport_manager->handle_reply(packet);
		}
	}
}

} // namespace communication
