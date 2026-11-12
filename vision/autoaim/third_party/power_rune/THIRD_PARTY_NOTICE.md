# Third-Party Notice: power_rune

## Provenance

- **Upstream repository:** SZURPVision/RP-26Rune (https://github.com/SZURPVision/RP-26Rune)
- **Vendored subtree:** `src/core/algorithm/power_rune/` → `third_party/power_rune/` (verbatim)
- **Upstream commit:** `7181abb35ffa282356324266427f9cc295f1218b` (2026-08-24, branch `main`, verified clean)
- **Upstream license:** MIT License — Copyright (c) 2026 SZURPVision (see upstream repo `LICENSE`)

## Local deviations

None. The vendored tree is byte-identical to the upstream subtree
(`diff -rq` against the upstream commit tree is empty, excluding this notice
file). Any future compile-required change MUST be minimized and recorded here
(file, line, reason).

## Notes

- This directory is built via `add_subdirectory(third_party/power_rune)` from
  the top-level `CMakeLists.txt`, placed after `add_subdirectory(src/core)`
  because `power_rune_lib` links the core targets `time_lib`,
  `transform_tools_lib`, `threads_lib`, `img_viz_lib`, `function_lib`,
  `config_loader_lib`, `foxglove_viz`, `foxglove_interface_lib`.
- `power_rune_interface_lib` is a CMake INTERFACE target (upstream design):
  the compiled entry points (`process_power_rune` / `get_rune_data`, from
  `interface/power_rune_interface.cpp`) live in `libpower_rune_lib.so`, which
  the interface target links transitively. Plugins must link
  `power_rune_interface_lib` only and must not include internal headers.
- Runtime config seed: repo-root `config/power_rune.json` (robot-ized copy of
  upstream `config/power_rune.json`; the loader path is derived from
  `/proc/self/exe` — see `config/json.hpp`).
