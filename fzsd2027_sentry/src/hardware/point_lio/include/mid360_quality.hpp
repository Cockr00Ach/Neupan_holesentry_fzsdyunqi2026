#pragma once
#include <cstdint>

// MID360 protocol §2.4: each low-six-bit pair is a confidence category.
// Legacy Livox tags use different return-number semantics; opt in per profile.
inline bool accept_mid360_quality(std::uint8_t tag, double range_squared,
                                  double near_range_squared) {
  const bool low = (tag & 3) >= 2 || ((tag >> 2) & 3) >= 2 || ((tag >> 4) & 3) >= 2;
  return !low && (range_squared > near_range_squared || (tag & 0x3f) == 0);
}
