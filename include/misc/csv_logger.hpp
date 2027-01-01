#pragma once

#include "utils.hpp"

namespace misc {

class CsvLogger {
  public:
	using clock = std::chrono::steady_clock;

	explicit CsvLogger(const std::string &prefix) : out(generate_timestamped_filename(prefix)), t0(clock::now()) {
		out << std::fixed << std::setprecision(8);

		write_header();

		worker = std::jthread([this](std::stop_token st) { loop(st); });
	}

	void log(const State &state);

  private:
	struct Sample {
		clock::time_point t;
		State state;
	};

	void write_header();
	void write_sample(const Sample &s);
	void loop(std::stop_token st);

	static std::string generate_timestamped_filename(const std::string &prefix) {
		auto now = std::chrono::system_clock::now();
		std::time_t now_time = std::chrono::system_clock::to_time_t(now);

		std::tm bt{};
		localtime_r(&now_time, &bt);

		std::ostringstream oss;
		oss << std::string(PROJECT_SOURCE_DIR) << "/logs/" << prefix << std::put_time(&bt, "%Y-%m-%d_%H-%M-%S") << ".csv";
		return oss.str();
	}

	std::ofstream out;
	std::jthread worker;

	std::mutex mutex;
	std::deque<Sample> queue;

	clock::time_point t0;
};

} // namespace misc
