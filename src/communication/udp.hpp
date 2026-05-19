#pragma once

#include <arpa/inet.h>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <Eigen/Dense>

namespace udp {

template<class T>
struct Field {
	std::string_view key;
	const T& value;
};

template<class T>
Field<T> make_field(std::string_view key, const T& value) {
	return {key, value};
}

template<class T>
auto telemetry_field(std::string_view key, const T& value) {
	return make_field(key, value);
}

inline void append_value(std::string& out, const Eigen::Vector3d& v) {
	char buf[128];
	const int n = std::snprintf(
		buf, sizeof(buf),
		"[%.6f, %.6f, %.6f]",
		v.x(), v.y(), v.z()
	);

	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		throw std::runtime_error("Failed to format Eigen::Vector3d");
	}

	out.append(buf, static_cast<std::size_t>(n));
}

inline void append_value(std::string& out, const Eigen::Vector2d& v) {
	char buf[128];
	const int n = std::snprintf(
		buf, sizeof(buf),
		"[%.6f, %.6f]",
		v.x(), v.y()
	);

	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		throw std::runtime_error("Failed to format Eigen::Vector2d");
	}

	out.append(buf, static_cast<std::size_t>(n));
}

inline void append_value(std::string& out, const Eigen::Quaterniond& q) {
	char buf[128];
	const int n = std::snprintf(
		buf, sizeof(buf),
		"[%.6f, %.6f, %.6f, %.6f]",
		q.w(), q.x(), q.y(), q.z()
	);

	if (n < 0 || n >= static_cast<int>(sizeof(buf))) {
		throw std::runtime_error("Failed to format Eigen::Quaterniond");
	}

	out.append(buf, static_cast<std::size_t>(n));
}

template<class T, std::enable_if_t<std::is_arithmetic_v<T>, int> = 0>
void append_value(std::string& out, T value) {
	out += std::to_string(value);
}

template<class T>
void append_field(std::string& out, const Field<T>& f) {
	out.push_back(',');
	out.push_back('"');
	out += f.key;
	out += "\":";
	append_value(out, f.value);
}

class UDP {
public:
	UDP(uint16_t port);

	void send(const char* json, size_t len);
	
	template<class... Fields>
	void send_telemetry(const Fields&... fields) {
		const std::int64_t t =
			std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::system_clock::now().time_since_epoch()
			).count();

		std::string json;
		json.reserve(256);
		json += "{\"t\":";
		json += std::to_string(t);

		(udp::append_field(json, fields), ...);

		json.push_back('}');
		send(json.data(), json.size());
	}
private:
	int sock = -1;
	sockaddr_in addr{};
};

}
