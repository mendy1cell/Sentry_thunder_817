# shinji global localization source import

This package is a **verbatim source import** of the second-tier global
localization (cold start) node from the owner-provided reference repository
`Global Localization`.

- Source tree: `/home/ben/VSG/参考/Global Localization` (package `shinji`)
- Reference Git commit: `8195e77b4e192bc67c1e8c8404ef82c7d8861a39`
- Upstream author: AphroraC <aphrorac@gmail.com>
- License: GPL-3.0 (LICENSE preserved; kept as an isolated vendor component)

## Function

TEASER++ coarse alignment (FPFH global features, no initial guess) followed
by small_gicp fine alignment, with temporal voxel filtering for dynamic
object removal. Subscribes the LIO registered cloud, aligns against the
three prior PCD maps (origin/filtered/features), and publishes the accepted
`map -> odom` correction (topic + optional TF).

## Excluded from the import

`build/`, `install/`, `log/`, `PROGRESS.md`, and the reference's prebuilt
`thirdparty/teaserpp/build` artifacts. TEASER++ is rebuilt in-tree from its
vendored source (see `thirdparty/teaserpp`).

## Local adaptations (recorded in import_manifest.json `adaptation`)

- `CMakeLists.txt`: install-relative `$ORIGIN` RPATH; teaser libraries
  installed next to the package libraries.
- `src/shinji/globalmap_server.cpp` + `src/shinji/shinji.cpp`: fail closed
  on an empty `globalmap_directory` and on an empty/unreadable prior map
  (the upstream logged an error and kept running; the reference also had
  undefined behavior calling `back()` on an empty directory string).
- `config/hero_normalized.json` + `launch/hero_shinji.launch.py`: normalized
  topics/frames (`/localization/cloud_registered`, map/odom/base_link),
  runtime-substituted map directory, `/shinji/query` remapped to
  `/localization/relocalize`.
- Alignment math (matching_cost_evaluater, static_point_extractor,
  teaser/gicp internals) is never adapted and stays hash-pinned to the
  reference commit.
