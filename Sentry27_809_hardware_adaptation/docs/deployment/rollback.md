# Rollback workflow

Rollback targets: **code rollback** (git) and **runtime rollback** (return to
the disabled/no-motion default).

## Code rollback

All adaptation commits live on `feat/hardware-adaptation-dual-lio` (remote
`mendy`). The main repo stays on the baseline `d96408c` and is never
modified by the adaptation.

Revert order is the reverse dependency order (highest task first):

```
git -C /home/ben/VSG/Sentry_thunder_817/Sentry27_809_hardware_adaptation log --oneline
# Identify the merge point: the last commit is the adaptation head.
# Partial rollback (e.g. remove only the LIO backends while keeping the
# protocol/bridge):
#   revert, in order: 18 docs, 14 selector, 13/11 backends, 16 modes,
#   15 rewiring, then keep 6-9.
```

- Revert one task at a time with `git revert --no-commit <commit>` and
  re-run the package tests before committing the revert.
- Full rollback: `git checkout d96408c` restores the exact baseline; the
  adaptation branch stays untouched on `mendy` for later reuse.
- Never force-push `mendy` and never touch read-only `origin`.

## Runtime rollback

1. Stop everything: `ros2 launch hero2025_nav_bringup modes_launch.py
   mode:=disabled` (default) — no nodes, no motion, no serial open.
2. Power down the bridge: ensure no process holds the serial device
   (`lsof /dev/serial/by-id/<name>`), then physically unplug or E-stop.
3. Restore the pre-adaptation HERO launch if needed: the original
   `bringup_launch.py`/`navigation_launch.py` remain in git history at the
   baseline commit.

## Safety invariants verified before any rollback is considered complete

- `hardware_bridge` is the sole MCU writer and writes an exact zero frame on
  startup, on watchdog expiry, and on every fault path.
- `fake_vel_transform` is the sole `/control/chassis_cmd_vel` publisher and
  emits exact positive zero whenever inputs are stale or invalid.
- The default bringup mode is `disabled`; no launch opens the serial device
  without an explicit, validated mode and profile.
