#pragma once
#include <cstddef>
namespace dog_map
{
// rog_map/inf_occ is always published in topic mode (also empty clouds, so a
// subscriber can clear vanished obstacles). In shared mode it only feeds
// RViz/debug tools, so publish only while someone listens.
inline bool shouldPublishInfOcc(bool shared_mode, std::size_t subscription_count)
{
  return !shared_mode || subscription_count > 0;
}
}  // namespace dog_map
