#pragma once

#include "gnss_ins_sim/gnss/gps.hpp"

#include <cmath>
#include <optional>
#include <stdexcept>

namespace gnss_ins_sim
{
// The origin is an initialization, not a correction event. Advance the clock
// only after a successful update; a screened epoch must not consume a slot.
class CorrectionSchedule
{
public:
  CorrectionSchedule(bool enabled, double hz)
  : enabled_(enabled), period_(hz > 0.0 ? 1.0 / hz : 0.0)
  {
    if (hz < 0.0 || !std::isfinite(hz) || !std::isfinite(period_)) {
      throw std::invalid_argument("gnss_fusion_rate_hz must be finite and non-negative");
    }
  }

  bool due(double t, std::optional<double> base_grid_s = {}) const
  {
    if (!enabled_ || !std::isfinite(t) || t <= last_ || t - last_ + 1e-6 < period_) {
      return false;
    }
    // Do not let one missing rover sample shift all subsequent RTK corrections
    // off the 1 Hz base grid when experimenting with whole-second intervals.
    if (base_grid_s && period_ >= 1.0 && std::abs(period_ - std::round(period_)) < 1e-6) {
      return std::abs(std::remainder(t - *base_grid_s, 1.0)) <= kBaseToleranceS;
    }
    return true;
  }

  double mark(double t)
  {
    const double dt = t - last_;
    last_ = t;
    return dt;
  }

private:
  bool enabled_;
  double period_;
  double last_ = 0.0;
};
}  // namespace gnss_ins_sim
