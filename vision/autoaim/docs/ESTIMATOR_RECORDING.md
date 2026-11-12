# Estimator recording

TrackerManager can optionally record a compact estimator stream to MCAP for
offline KalmanNet/GRU dataset generation. The recorder is disabled in the
production configuration and has no writer thread or file handle when disabled.
The enable switch is read during TrackerManager startup, so restart the
application after changing it.

Enable it temporarily in `config/switches.json`:

```json
"estimator_record": { "enable": 1 }
```

The limits and output directory are in
`config/plugins/TrackerManager.json`:

```json
"estimator_record": {
    "path": "logs/estimator",
    "max_total_gib": 50,
    "segment_gib": 1,
    "min_free_gib": 5,
    "queue_size": 4096
}
```

The writer creates a new `session_<timestamp>_<pid>/` directory for every
invocation, then writes `estimator_<index>.mcap` segments and publishes one custom
binary message per processed auto-aim frame on
`/autoaim/estimator/frame`. The payload schema is versioned and contains the
timestamp, measurement, posterior 12D state, NIS, distance and tracker flags.

The 50 GiB limit applies to one recording session; old session directories are
never overwritten or counted against a new session. Recording is stopped before
the total reaches 50 GiB, when the filesystem has
less than 5 GiB available, when the bounded queue is full, or when a writer
error occurs. Queue overflow drops a record instead of blocking the tracking
thread. The replay/decoder tool is intentionally separate from the runtime and
can consume these MCAP files offline.
