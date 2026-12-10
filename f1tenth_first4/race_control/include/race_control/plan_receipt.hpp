#pragma once

#include <cstdint>

namespace race_control
{
// Receipt age uses steady time. Header timestamps identify distinct observations;
// replaying the same observation must not renew its receipt deadline.
struct PlanReceipt
{
  bool received{false};
  std::int32_t sec{0};
  std::uint32_t nanosec{0};
  double rx{0.0};

  bool accept(std::int32_t s, std::uint32_t ns, double t)
  {
    if (received && s == sec && ns == nanosec) {return false;}
    received = true;
    sec = s;
    nanosec = ns;
    rx = t;
    return true;
  }

  bool fresh(double t, double timeout) const
  {
    return received && t >= rx && t - rx < timeout;
  }
};
}  // namespace race_control
