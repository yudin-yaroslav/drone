#pragma once

#include "madgwick.hpp"

namespace motors {

class ESCController {
  public:
	ESCController();

	void attach_madgwick(filters::Madgwick *new_madgwick);

  private:
	filters::Madgwick *madgwick = nullptr;

	mutable std::mutex data_mutex;

	static constexpr std::string_view log_name = "ESCController";
};

} // namespace motors
