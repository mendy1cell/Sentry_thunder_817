// Copyright 2026 HERO Sentry maintainers
// Licensed under the Apache License, Version 2.0

// Single source of truth for both sides; vision/autoaim includes it as
// <sentry_hardware_bridge/shm_protocol.hpp> (no copy). Bump kShmProtocolVersion on any layout change
//
// Shared-memory protocol between hardware_bridge (Sentry_thunder_817) and the
// AutoAim vision process. std-only, no ROS. Two POSIX shm regions, each with
// exactly one writer:
//   /sentry_b2v  bridge -> vision : attitude ring (64), referee snapshot
//   /sentry_v2b  vision -> bridge : 0xA5/0xA6 command (v2b), selected target
// Both regions are created and initialised by the bridge (shm_open O_CREAT);
// the vision process attaches, validates magic/version/total_size, then calls
// begin_session() (new epoch) and beat()s a heartbeat every cycle.
//
// Clocks: *_mono_ns is std::chrono::steady_clock (CLOCK_MONOTONIC on Linux,
// shared between processes); *_real_ns is std::chrono::system_clock.
//
// Concurrency: every payload sits behind a seqlock (odd sequence = write in
// progress). Payload words are copied with relaxed 64-bit atomic accesses, so
// concurrent read/write is race-free; the reader retries (bounded) on odd or
// changed sequence and reports failure if it cannot get a consistent copy.
// Single writer per lock.

#ifndef SENTRY_HARDWARE_BRIDGE__SHM_PROTOCOL_HPP_
#define SENTRY_HARDWARE_BRIDGE__SHM_PROTOCOL_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace sentry_shm {

inline constexpr std::uint32_t kShmProtocolVersion = 1U;

constexpr std::uint32_t make_magic(const char a, const char b, const char c,
                                   const char d) {
  return static_cast<std::uint32_t>(static_cast<unsigned char>(a)) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(b)) << 8U) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(c)) << 16U) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(d)) << 24U);
}
inline constexpr std::uint32_t kMagicB2v = make_magic('S', 'B', '2', 'V');
inline constexpr std::uint32_t kMagicV2b = make_magic('S', 'V', '2', 'B');

inline constexpr const char *kDefaultB2vName = "/sentry_b2v";
inline constexpr const char *kDefaultV2bName = "/sentry_v2b";

inline constexpr std::size_t kAttitudeRingSize = 64U;
inline constexpr int kSeqlockMaxRetries = 100;
// Freshness limits the bridge applies to the vision side.
inline constexpr std::int64_t kHeartbeatTimeoutNs = 50'000'000;
inline constexpr std::int64_t kCommandTimeoutNs = 100'000'000;

inline std::uint64_t now_mono_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::steady_clock::now().time_since_epoch())
          .count());
}
inline std::uint64_t now_real_ns() noexcept {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
}

// ---------------------------------------------------------------- seqlock --

template <class T> struct Seqlocked {
  static_assert(std::is_trivially_copyable_v<T>, "payload must be POD");
  static_assert(sizeof(T) % 8U == 0U, "payload size must be a multiple of 8");
  static_assert(alignof(T) <= 8U, "payload alignment must be <= 8");
  std::atomic<std::uint32_t> seq; // odd = writer active
  std::uint32_t reserved;
  T value;
};

namespace detail {
using Word = std::uint64_t __attribute__((may_alias));
} // namespace detail

// Writer side. begin returns the token to pass to end. After begin the
// sequence is odd; after end it is the next even value.
template <class T> std::uint32_t seqlock_write_begin(Seqlocked<T> &lock) {
  const std::uint32_t seq = lock.seq.load(std::memory_order_relaxed);
  lock.seq.store(seq + 1U, std::memory_order_relaxed);
  std::atomic_thread_fence(std::memory_order_release);
  return seq;
}
template <class T>
void seqlock_write_end(Seqlocked<T> &lock, const std::uint32_t token) {
  lock.seq.store(token + 2U, std::memory_order_release);
}
template <class T> void seqlock_write(Seqlocked<T> &lock, const T &value) {
  const std::uint32_t token = seqlock_write_begin(lock);
  std::array<std::uint64_t, sizeof(T) / 8U> words;
  std::memcpy(words.data(), &value, sizeof(T));
  auto *dst = reinterpret_cast<detail::Word *>(&lock.value);
  for (std::size_t i = 0U; i < words.size(); ++i) {
    __atomic_store_n(dst + i, words[i], __ATOMIC_RELAXED);
  }
  seqlock_write_end(lock, token);
}

// Reader side: copy-and-retry, at most max_retries attempts. Returns false if
// no consistent copy was obtained (writer stuck odd, or constantly writing);
// out is untouched in that case.
template <class T>
bool seqlock_read(const Seqlocked<T> &lock, T &out,
                  const int max_retries = kSeqlockMaxRetries) {
  std::array<std::uint64_t, sizeof(T) / 8U> words;
  const auto *src = reinterpret_cast<const detail::Word *>(&lock.value);
  for (int attempt = 0; attempt < max_retries; ++attempt) {
    const std::uint32_t before = lock.seq.load(std::memory_order_acquire);
    if ((before & 1U) != 0U) {
      continue;
    }
    for (std::size_t i = 0U; i < words.size(); ++i) {
      words[i] = __atomic_load_n(src + i, __ATOMIC_RELAXED);
    }
    std::atomic_thread_fence(std::memory_order_acquire);
    if (lock.seq.load(std::memory_order_relaxed) == before) {
      std::memcpy(&out, words.data(), sizeof(T));
      return true;
    }
  }
  return false;
}

// ----------------------------------------------------------------- header --

struct ShmHeader {
  std::uint32_t magic;                    // @0
  std::uint32_t version;                  // @4
  std::uint32_t total_size;               // @8  sizeof the whole region
  std::atomic<std::uint32_t> writer_pid;  // @12
  std::atomic<std::uint64_t> epoch;       // @16 new value every writer start
  std::atomic<std::uint64_t> heartbeat_mono_ns; // @24 refreshed every cycle
  std::uint8_t reserved[32];              // @32
};
static_assert(sizeof(ShmHeader) == 64U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, magic) == 0U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, version) == 4U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, total_size) == 8U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, writer_pid) == 12U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, epoch) == 16U, "ShmHeader layout");
static_assert(offsetof(ShmHeader, heartbeat_mono_ns) == 24U,
              "ShmHeader layout");
static_assert(std::atomic<std::uint64_t>::is_always_lock_free &&
                  std::atomic<std::uint32_t>::is_always_lock_free,
              "shm atomics must be lock-free");

enum class HeaderCheck : std::uint8_t { ok, bad_magic, bad_version, bad_size };

// Creator (bridge) initialisation: header only, writer_pid/epoch/heartbeat 0.
inline void header_init(ShmHeader &h, const std::uint32_t magic,
                        const std::uint32_t total_size) {
  h.magic = magic;
  h.version = kShmProtocolVersion;
  h.total_size = total_size;
  h.writer_pid.store(0U, std::memory_order_relaxed);
  h.epoch.store(0U, std::memory_order_relaxed);
  h.heartbeat_mono_ns.store(0U, std::memory_order_release);
}
inline HeaderCheck header_check(const ShmHeader &h,
                                const std::uint32_t magic,
                                const std::uint32_t total_size) {
  if (h.magic != magic) {
    return HeaderCheck::bad_magic;
  }
  if (h.version != kShmProtocolVersion) {
    return HeaderCheck::bad_version;
  }
  if (h.total_size != total_size) {
    return HeaderCheck::bad_size;
  }
  return HeaderCheck::ok;
}
// Writer start: publish pid and a fresh epoch, then heartbeat.
inline void header_begin_session(ShmHeader &h, const std::uint32_t pid,
                                 const std::uint64_t new_epoch) {
  h.writer_pid.store(pid, std::memory_order_relaxed);
  h.epoch.store(new_epoch, std::memory_order_relaxed);
  h.heartbeat_mono_ns.store(now_mono_ns(), std::memory_order_release);
}
inline void header_beat(ShmHeader &h) {
  h.heartbeat_mono_ns.store(now_mono_ns(), std::memory_order_release);
}
// True when the heartbeat is non-zero and not older than timeout_ns.
inline bool header_alive(const ShmHeader &h, const std::uint64_t now_ns,
                         const std::int64_t timeout_ns) {
  const std::uint64_t beat = h.heartbeat_mono_ns.load(std::memory_order_acquire);
  if (beat == 0U) {
    return false;
  }
  const auto age = static_cast<std::int64_t>(now_ns - beat);
  return age <= timeout_ns;
}

// ------------------------------------------------------------ b2v payloads --

// One sample per received 0x5A or 0x5E packet. Fields not yet seen are 0 and
// the corresponding HAVE_* flag is clear.
inline constexpr std::uint32_t kAttFlagDetectBlue = 1U << 0U;  // 0x5A detect_color==blue
inline constexpr std::uint32_t kAttFlagResetTracker = 1U << 1U; // 0x5A
inline constexpr std::uint32_t kAttFlagRuneEnable = 1U << 2U;   // 0x5A
inline constexpr std::uint32_t kAttFlagSmallYawReady = 1U << 3U; // 0x5E
inline constexpr std::uint32_t kAttFlagHaveVision = 1U << 4U;   // 0x5A seen
inline constexpr std::uint32_t kAttFlagHaveGimbal = 1U << 5U;   // 0x5E seen

struct AttitudeSample {
  std::uint64_t index;      // @0  1-based running sample number; 0 = empty
  std::uint64_t rx_mono_ns; // @8
  std::uint64_t rx_real_ns; // @16
  float roll;               // @24 0x5A
  float pitch;              // @28 0x5A
  float yaw;                // @32 0x5A
  float gimbal_roll;        // @36 0x5E
  float gimbal_pitch;       // @40 0x5E
  float small_yaw_abs;      // @44 0x5E
  float big_yaw_abs;        // @48 0x5E
  float small_yaw_rel;      // @52 0x5E
  std::uint32_t flags;      // @56 kAttFlag*
  std::uint32_t source;     // @60 0x5A or 0x5E: packet that created the sample
};
static_assert(sizeof(AttitudeSample) == 64U, "AttitudeSample layout");
static_assert(offsetof(AttitudeSample, rx_mono_ns) == 8U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, rx_real_ns) == 16U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, roll) == 24U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, yaw) == 32U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, small_yaw_abs) == 44U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, small_yaw_rel) == 52U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, flags) == 56U, "AttitudeSample");
static_assert(offsetof(AttitudeSample, source) == 60U, "AttitudeSample");

struct AttitudeRing {
  std::atomic<std::uint64_t> count; // total samples ever pushed (= newest index)
  std::uint8_t reserved[56];
  Seqlocked<AttitudeSample> slots[kAttitudeRingSize];
};
static_assert(sizeof(Seqlocked<AttitudeSample>) == 72U, "ring slot layout");
static_assert(sizeof(AttitudeRing) == 64U + 64U * 72U, "AttitudeRing layout");
static_assert(offsetof(AttitudeRing, slots) == 64U, "AttitudeRing layout");

// Writer: assigns sample.index = count + 1, stores into slot index % 64, then
// publishes count with release semantics.
inline std::uint64_t ring_push(AttitudeRing &ring, AttitudeSample sample) {
  const std::uint64_t index = ring.count.load(std::memory_order_relaxed) + 1U;
  sample.index = index;
  seqlock_write(ring.slots[index % kAttitudeRingSize], sample);
  ring.count.store(index, std::memory_order_release);
  return index;
}
inline std::uint64_t ring_count(const AttitudeRing &ring) {
  return ring.count.load(std::memory_order_acquire);
}
// Reader: fetch the sample with running number `index` (1-based). False if it
// does not exist yet, has been overwritten, or could not be read consistently.
inline bool ring_read(const AttitudeRing &ring, const std::uint64_t index,
                      AttitudeSample &out) {
  const std::uint64_t count = ring_count(ring);
  if (index == 0U || index > count || count - index >= kAttitudeRingSize) {
    return false;
  }
  AttitudeSample tmp;
  if (!seqlock_read(ring.slots[index % kAttitudeRingSize], tmp)) {
    return false;
  }
  if (tmp.index != index) {
    return false; // slot already reused by a newer sample
  }
  out = tmp;
  return true;
}
inline bool ring_latest(const AttitudeRing &ring, AttitudeSample &out) {
  // A push may land between count load and slot read; retry on the new count.
  for (int attempt = 0; attempt < 4; ++attempt) {
    const std::uint64_t count = ring_count(ring);
    if (count == 0U) {
      return false;
    }
    if (ring_read(ring, count, out)) {
      return true;
    }
  }
  return false;
}

inline constexpr std::uint8_t kRefValidHp = 1U << 0U;     // 0x5B seen
inline constexpr std::uint8_t kRefValidGame = 1U << 1U;   // 0x5C seen
inline constexpr std::uint8_t kRefValidRobot = 1U << 2U;  // 0x5D seen

// robot_hp order: red 1,2,3,4,5,7,outpost,base then blue 1,2,3,4,5,7,outpost,base.
struct RefereeSnapshot {
  std::uint64_t update_id;        // @0  +1 on every update
  std::uint64_t rx_mono_ns;       // @8
  std::uint16_t robot_hp[16];     // @16
  std::uint16_t stage_remain_time; // @48 0x5C
  std::uint16_t current_hp;       // @50 0x5D
  std::uint16_t shooter_heat;     // @52 0x5D
  std::uint8_t game_progress;     // @54 0x5C
  std::uint8_t robot_id;          // @55 0x5D
  std::uint8_t team_color;        // @56 0x5D, 0 = red, 1 = blue (own team)
  std::uint8_t is_attacked;       // @57 0x5D
  std::uint8_t valid_mask;        // @58 kRefValid*
  std::uint8_t reserved[5];       // @59
};
static_assert(sizeof(RefereeSnapshot) == 64U, "RefereeSnapshot layout");
static_assert(offsetof(RefereeSnapshot, rx_mono_ns) == 8U, "RefereeSnapshot");
static_assert(offsetof(RefereeSnapshot, robot_hp) == 16U, "RefereeSnapshot");
static_assert(offsetof(RefereeSnapshot, stage_remain_time) == 48U,
              "RefereeSnapshot");
static_assert(offsetof(RefereeSnapshot, game_progress) == 54U,
              "RefereeSnapshot");
static_assert(offsetof(RefereeSnapshot, valid_mask) == 58U, "RefereeSnapshot");

struct B2vRegion {
  ShmHeader header;                      // @0
  AttitudeRing ring;                     // @64
  Seqlocked<RefereeSnapshot> referee;    // @4736
};
static_assert(offsetof(B2vRegion, ring) == 64U, "B2vRegion layout");
static_assert(offsetof(B2vRegion, referee) == 64U + sizeof(AttitudeRing),
              "B2vRegion layout");
static_assert(sizeof(B2vRegion) == 64U + 4672U + 72U, "B2vRegion layout");

// ------------------------------------------------------------ v2b payloads --

inline constexpr std::uint8_t kCmdKindNone = 0U;
inline constexpr std::uint8_t kCmdKindVision = 1U; // -> 0xA5
inline constexpr std::uint8_t kCmdKindRune = 2U;   // -> 0xA6

// kind 1 (0xA5) bits = byte1 of the frame:
//   bit0 tracking | bit1 allow_fire | bits2-4 id | bits5-7 armors_num
//   f[0..11] = x y z yaw vx vy vz v_yaw r1 r2 dz dz2
// kind 2 (0xA6) bits: bit0 fire_advice
//   f[0..4] = yaw pitch yaw_diff pitch_diff distance, f[5..11] unused (0)
inline constexpr std::uint8_t kVisionBitTracking = 1U << 0U;
inline constexpr std::uint8_t kVisionBitAllowFire = 1U << 1U;
inline constexpr std::uint8_t kRuneBitFireAdvice = 1U << 0U;
constexpr std::uint8_t pack_vision_bits(const bool tracking, const bool allow_fire,
                                        const std::uint8_t id,
                                        const std::uint8_t armors_num) {
  return static_cast<std::uint8_t>((tracking ? 1U : 0U) |
                                   (allow_fire ? 2U : 0U) | ((id & 7U) << 2U) |
                                   ((armors_num & 7U) << 5U));
}

struct V2bCommand {
  std::uint64_t cmd_id;       // @0  +1 for every new command; 0 = none yet
  std::uint64_t stamp_mono_ns; // @8  time the command was produced
  std::uint8_t kind;          // @16 kCmdKind*
  std::uint8_t bits;          // @17 see above
  std::uint8_t reserved[6];   // @18
  float f[12];                // @24
};
static_assert(sizeof(V2bCommand) == 72U, "V2bCommand layout");
static_assert(offsetof(V2bCommand, stamp_mono_ns) == 8U, "V2bCommand layout");
static_assert(offsetof(V2bCommand, kind) == 16U, "V2bCommand layout");
static_assert(offsetof(V2bCommand, bits) == 17U, "V2bCommand layout");
static_assert(offsetof(V2bCommand, f) == 24U, "V2bCommand layout");

// Mirrors AutoAim bridge_protocol::SelectedTargetData (79 B packed) with
// natural alignment, plus update_id / stamp. enemy_color 0 = red, 1 = blue;
// mode = AimMode enum value; id = kTargetIdMap encoding (0 outpost/none,
// 1..5, 6 guard, 7 base); state = x y z yaw vx vy vz v_yaw r1 r2 dz dz2.
struct SelectedTargetShm {
  std::uint64_t update_id;      // @0  +1 on every write
  std::uint64_t stamp_mono_ns;  // @8
  double yaw;                   // @16 ECSData attitude summary
  double pitch;                 // @24
  double roll;                  // @32
  float state[12];              // @40
  std::uint8_t enemy_color;     // @88
  std::uint8_t is_start;        // @89
  std::uint8_t is_ready;        // @90
  std::uint8_t mode;            // @91
  std::uint8_t tracking;        // @92
  std::uint8_t id;              // @93
  std::uint8_t armors_num;      // @94
  std::uint8_t reserved;        // @95
};
static_assert(sizeof(SelectedTargetShm) == 96U, "SelectedTargetShm layout");
static_assert(offsetof(SelectedTargetShm, yaw) == 16U, "SelectedTargetShm");
static_assert(offsetof(SelectedTargetShm, state) == 40U, "SelectedTargetShm");
static_assert(offsetof(SelectedTargetShm, enemy_color) == 88U,
              "SelectedTargetShm");
static_assert(offsetof(SelectedTargetShm, armors_num) == 94U,
              "SelectedTargetShm");

struct V2bRegion {
  ShmHeader header;                         // @0
  Seqlocked<V2bCommand> cmd;                // @64
  Seqlocked<SelectedTargetShm> selected;    // @144
};
static_assert(sizeof(Seqlocked<V2bCommand>) == 80U, "v2b cmd lock layout");
static_assert(sizeof(Seqlocked<SelectedTargetShm>) == 104U, "selected layout");
static_assert(offsetof(V2bRegion, cmd) == 64U, "V2bRegion layout");
static_assert(offsetof(V2bRegion, selected) == 144U, "V2bRegion layout");
static_assert(sizeof(V2bRegion) == 248U, "V2bRegion layout");

} // namespace sentry_shm

#endif
