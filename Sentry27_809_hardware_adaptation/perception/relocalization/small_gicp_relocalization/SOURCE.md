# small_gicp_relocalization source import

This package is a **verbatim source import** of the first-tier
map->odom relocalization node used on the owner's actual robot.

- Source tree: `sentry_526night (superlio)`
  `rm_navigation_526/src/rm_localization/small_gicp_relocalization`
- Authoritative Git commit: `f7997ba6f686869810d1fec0e13cf92ede226f88`
- Upstream origin: SMBU-PolarBear-Robotics-Team/small_gicp_relocalization
- License: Apache-2.0 (LICENSE preserved)

## Function

Subscribes the LIO registered cloud (`odom` frame), aligns it against a
prior PCD map with small_gicp, and publishes the accepted `map -> odom`
transform. Acceptance gates: minimum inliers, maximum mean error, finite
transform, optional ground-plane constraint, and per-correction
translation/yaw jump limits. Initial alignment comes from the `init_pose`
parameter, RViz `/initialpose`, or a one-shot seed on `seed_topic`
(`scpp/map_to_odom_seed`); `require_seed_for_initial_alignment` can fail
closed until a seed arrives.

## Local adaptations (recorded in import_manifest.json `adaptation`)

- CMake `FetchContent(small_gicp)` replaced by a vendored thirdparty copy
  so the build never depends on network access.
- Normalization changes are listed per file as they are made; registration
  math (`ground_constraint`, `prior_map_transform`, registration core) is
  never adapted and stays hash-pinned to the source commit.

## Excluded from the import

`.github/`, `.gitignore`, `.pre-commit-config.yaml`, `.clang-format`,
`.clang-tidy` (CI and repo tooling of the upstream project).
