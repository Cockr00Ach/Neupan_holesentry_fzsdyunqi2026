#pragma once
#include <cstdint>
#include <limits>

namespace livox_ros {
// Validate in uint64 BEFORE conversion to CustomPoint's uint32 nanosecond offset.
// Per-point ordering is not required: MID360 packets contain interleaved lines.
template<class Points>
bool valid_frame_times(const Points &points, std::uint64_t base, std::uint64_t max_span) {
  if (points.empty()) return false;
  for (const auto &point : points) {
    if (point.offset_time < base) return false;
    const auto offset = point.offset_time - base;
    if (offset > max_span || offset > std::numeric_limits<std::uint32_t>::max()) return false;
  }
  return true;
}
inline bool discontinuous_packet(std::uint64_t next, std::uint64_t previous) {
  return (next > previous && next - previous > 250000000ULL)
      || (next < previous && previous - next > 10000000ULL);
}
}
