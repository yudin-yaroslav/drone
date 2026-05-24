#pragma once

#include "sensor.hpp"
#include <Eigen/Core>
#include <atomic>
#include <random>

namespace telemetry {

class NEO6M : public Sensor {
  public:
	NEO6M(bool run_update_thread = true);
	bool reset() override;

	const Eigen::Vector2d get_location() const;

  private:
	void update();

	// TODO: implement real gps data
	std::random_device rd;
	std::mt19937 gen;
	std::uniform_real_distribution<float> dist;

	std::atomic<double> x{0.0}, y{0.0};
};

} // namespace telemetry
