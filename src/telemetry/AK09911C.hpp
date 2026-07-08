// AK09911C
//
// See the datasheet:
// https://www.allelcoelec.com/datasheets.b7/AK09911C.pdf?srsltid=AfmBOopB7wUiz_fYuzZHQEyx_0QNx4thF6Imxj84beRCzpXRru6FTRlx

#pragma once

#include "utils.hpp"
#include <condition_variable>

namespace telemetry {

class AK09911C {
  public:
	static constexpr std::uint8_t addr = 0x0D;

	static constexpr std::uint8_t wia1 = 0x00;
	static constexpr std::uint8_t wia2 = 0x01;
	static constexpr std::uint8_t wia1_value = 0x48;
	static constexpr std::uint8_t wia2_value = 0x05;

	static constexpr std::uint8_t st1 = 0x10;
	static constexpr std::uint8_t st2 = 0x18;
	static constexpr std::uint8_t srst_bit = 0;
	static constexpr std::uint8_t drdy_bit = 0;
	static constexpr std::uint8_t hofs_bit = 3;

	static constexpr std::uint8_t hxl = 0x11;
	static constexpr std::uint8_t hxh = 0x12;
	static constexpr std::uint8_t hyl = 0x13;
	static constexpr std::uint8_t hyh = 0x14;
	static constexpr std::uint8_t hzl = 0x15;
	static constexpr std::uint8_t hzh = 0x16;

	static constexpr std::uint8_t cntl2 = 0x31;
	static constexpr std::uint8_t cntl3 = 0x32;

	static constexpr std::uint8_t mode_power_down = 0x00;
	static constexpr std::uint8_t mode_single_meas = 0x01;
	static constexpr std::uint8_t mode_cont_10hz = 0x02;
	static constexpr std::uint8_t mode_cont_20hz = 0x04;
	static constexpr std::uint8_t mode_cont_50hz = 0x06;
	static constexpr std::uint8_t mode_cont_100hz = 0x08;

	static constexpr std::string_view log_name = "AK09911C";

	AK09911C(bool enabled, ExceptionChannel &exception_channel);
	~AK09911C();

	Vec3 get_flux() const;
	double get_yaw() const;
	double get_frequency() const { return frequency_hz.load(std::memory_order_relaxed); }

	void calibrate_flux(bool load_from_file, bool save_to_file);

	std::condition_variable cv;
	bool data_ready{false};
	void wait_for_data();

  private:
	std::optional<Eigen::Vector3i> read_raw_flux();
	Vec3 calc_flux(Vec3 raw_flux) const;
	void loop(std::stop_token st);

	int f_dev{-1};
	std::atomic<bool> calibrated{false};

	mutable std::mutex data_mutex;
	std::atomic<bool> mock_data;
	Vec3 flux{Vec3::Zero()};
	std::atomic<double> frequency_hz{0.0};

	Mat3 A_flux;
	Vec3 b_flux;
	void read_calib();
	void write_calib();

	std::jthread worker;
	ExceptionChannel &exception_channel;
};

} // namespace telemetry
