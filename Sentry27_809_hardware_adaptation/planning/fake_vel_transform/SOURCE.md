# Source provenance

This package is an Apache-2.0 adaptation of the owner-approved actual-car
`fake_vel_transform` package by Lihan Chen. The original copyright and license
notice are retained on the adapted C++ interface and implementation.

The imported content was present byte-for-byte in both owner-provided source
trees for all six package files:

- `/home/ben/VSG/sentry_526night (副本)/rm_navigation_526/src/rm_navigation/fake_vel_transform`
- `/home/ben/VSG/sentry_526night (superlio)/rm_navigation_526/src/rm_navigation/fake_vel_transform`

The authoritative Git source anchoring all six independently verified imports
is commit `f7997ba6f686869810d1fec0e13cf92ede226f88`. Only
`src/fake_vel_transform.cpp` is an entry pinned by the Task 22 manifest,
`docs/hardware/actual-robot-source-manifest.json`, SHA-256
`05f61e269194a3d454cbf137b4fcdef7660740c7e5ae592cdd5b950e14a10ede`.
The other five files are not Task 22 manifest entries. Their provenance is the
two byte-identical owner trees, the hashes below, and the authoritative Git
commit. `SOURCE_IMPORTS.json` is the package-local machine-readable record of
that distinction.

## Original file hashes

| Source file | SHA-256 |
| --- | --- |
| `CMakeLists.txt` | `a52cba293f0a5bd2d9c6b08a54e67123be84a3cc9b94a611ebddd30b556f0cac` |
| `package.xml` | `4754fd95c0e14cb43da5fe032a6a9f47b491db47a3d694780d46cc76fdd90910` |
| `include/fake_vel_transform/fake_vel_transform.hpp` | `7acb32993b2005d125e7385d8ff71bde57ea94f0bb2e40946768d146dbe67ec3` |
| `src/fake_vel_transform.cpp` | `8ac977958f17714c7a425fab3d2f02450a4e0d851e1a5728387932283092c73f` |
| `launch/fake_vel_transform.launch.py` | `9c49daf9784033629314a5ca4f48db4ed629e242d2a08a37f44b9bca52923fe4` |
| `README.md` | `0929ab855d6f12b8bd60b949cf2cfe8a8fb9c03a0088153187a5e5e567cbf6e0` |

No `build/`, `install/`, `log/`, bag, map, or point-cloud artifact was copied.

## HERO modifications

- Preserved the quarter-plan pose selection and exact evidenced planar rotation.
- Preserved optional input angular-z forwarding plus bounded static/dynamic spin.
- Replaced TF lookup/publication with validated odometry and path quaternions.
- Fixed normalized HERO command, odometry, plan, and spin topics.
- Added steady-clock freshness, vector-norm saturation, exact safety zeros, and
  typed fail-closed status.
- Require quaternion norms in the inclusive symmetric interval from one ULP
  below `1 - 1e-6` through one ULP above `1 + 1e-6` before normalization. This
  accepts ordinary double-precision ROS serialization drift while rejecting
  scaled, tiny, denormal-only, and huge orientations.
- Saturate planar and angular command inputs before rotation or addition, so
  finite extremes cannot trigger overflow or invalid floating operations.
- Publish positive zero immediately from the serialized publisher matched event
  when state is unsafe. A 10 ms watchdog and 20 ms/50 Hz unsafe backup remain;
  reliable volatile QoS is unchanged.
- Added strict bench/hardware profiles and process-wide sole-publisher ownership.
- Bind a fixed per-UID Linux abstract `AF_UNIX` socket before publisher creation;
  kernel descriptor lifetime provides duplicate exclusion and abrupt-death
  recovery without a filesystem pathname.
- Added deterministic core, profile, source, lock, and ROS graph tests.
