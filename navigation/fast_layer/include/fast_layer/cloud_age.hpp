#pragma once
#include <cstdint>

namespace fast_layer
{
// True when a cloud received/stamped at `stamp_ns` is older than `max_age_s`
// at `now_ns`. max_age_s <= 0 (or NaN) disables the check. A stamp in the
// future (clock jump) is never stale.
inline bool isCloudStale(int64_t now_ns, int64_t stamp_ns, double max_age_s)
{
  if (!(max_age_s > 0.0)) {
    return false;
  }
  const int64_t age_ns = now_ns - stamp_ns;
  if (age_ns <= 0) {
    return false;
  }
  return static_cast<double>(age_ns) > max_age_s * 1e9;
}
}  // namespace fast_layer
