#pragma once
// ============================================================================
// ArmorClass — THE single source of truth for armor identities.
//
// Enum values and name strings are byte-identical to the former
// nndet::ArmorNumber / nndet::kArmorNames (detector/include/nn_detector.hpp)
// and its hand-copied mirrors (armor_solver.hpp, PlannerControl.cpp), which
// this header replaces. NNArmorInfo::num carries the enum VALUE, i.e. the
// index into kArmorClassNames — every consumer (detector / tracker / fire
// control) maps num -> kArmorClassNames[num].
//
// Boundary tables kept elsewhere by contract (do NOT merge here):
//   - label.txt     : classic mlp model contract (different order, task-owned)
//   - kTargetIdMap  : electrical-control protocol contract (FireResult.hpp)
// ============================================================================

#include <array>

enum class ArmorClass : int
{
    SENTRY = 0,
    NO1,
    NO2,
    NO3,
    NO4,
    NO5,
    OUTPOST,
    BASE,
    BASE_BIG
};

inline constexpr std::array<const char *, 9> kArmorClassNames = {
    "guard", "1", "2", "3", "4", "5", "outpost", "base", "base_big"};

inline constexpr int kArmorClassCount = 9;
