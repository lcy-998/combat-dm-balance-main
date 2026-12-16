# Stair entry diagnostics

`g_rl_stair_debug` contains unsigned bit masks. A set bit means that condition
was not met; multiple bits can be set. The symbolic bit values are defined in
`rl_stair.h`. These fields describe entry detection, not fault codes.

- `entry_unmet`: `RL_STAIR_ENTRY_*` flags for the chassis entry gates. The
  `FEEDBACK`, `POSE`, and `IMU_NEW` bits are evaluated only when
  `entry_sample_valid` is 1. Other entry bits are evaluated every task.
- `detect_valid`: when 1, the following masks describe the last eligible IDLE
  sample, at `detect_tick_ms`. They are retained while the Stair sequence is
  active or stopped. When 0 they must not be interpreted.
- `detect_unmet`: `RL_STAIR_DETECT_*` flags for braking, sustained impact
  and sample continuity. Anchor and holdover flags are reserved and clear;
  neither path uses a ground reference. Quick and sustained impact are
  alternatives, so their flags do not all have to clear simultaneously.
- `impact_evidence_unmet`: `RL_STAIR_IMPACT_*` flags for the four alternative
  pieces of sustained-impact evidence. Any one can satisfy that part.
- `brake_unmet`: `RL_STAIR_BRAKE_*` flags. `RECENT` is the actual 75 ms
  brake latch; the other flags describe the current sample's ability to set
  it, so they can be set while `RECENT` is clear.
- `floor_quiet_unmet` and `floor_rolling_unmet`: diagnostic-only
  `RL_STAIR_FLOOR_*` flags for floor estimation, not entry or return gates.
- `quick_unmet[0]` and `[1]`: `RL_STAIR_QUICK_*` flags for left and right
  wheel, respectively. `SHOCK` describes the current sample; `LATCH` is the
  retained 25 ms shock event. A current shock is not required on every sample
  after latching. If `RL_STAIR_DETECT_SAMPLE_INTERVAL` is set, quick and shock
  masks are unavailable for that sample.
- `shock_normal_unmet`, `shock_braked_unmet`, `shock_staged_unmet`, and
  `shock_strong_unmet`: `RL_STAIR_SHOCK_*` flags for each wheel and each
  alternative wheel-speed-drop path. These describe the current sample, not
  a previously latched event. The exact thresholds are in `quick_impact()`.
- `holdover_unmet[0]` and `[1]`: reserved and always zero.

Pitch, pitch rate and leg swing in impact detection use magnitudes. The quick
path requires `|pitch| <= 0.14 rad` and an increase in swing magnitude since
the shock. The sustained path still requires recent braking and 20 ms of
matching impact conditions. Ground reference is not required for entry or
return; return uses estimated wheel loads, body height, leg angles and the
support-time window, which cannot by itself prove that wheels are on a tread.

The same masks are recorded in each `g_rl_capture` record with a `stair_`
prefix (schema version 4). Capture runs at the nominal 5 ms control period;
the 128-record ring retains about 0.64 s. `stair_detect_tick_ms` identifies
the detection sample when masks are retained from an earlier cycle. Entry
values can change immediately after a successful transition. On zero force,
the stop record is written and capture freezes; the next non-zero-force mode
automatically rearms and discards the old ring metadata. A fresh zero-force
command resets the Stair state before the stop record, so inspect preceding
records for its last detection masks. Rebuild and flash firmware before use;
binary readers must use the version 4 record layout and `record_bytes`.

`g_rl_capture_status` is a separate, versioned 128-record status ring in
RAM_D1. It samples at 50 ms intervals (nominally 20 Hz) and retains roughly
6.3 seconds once full. A stop writes an additional final sample and freezes
both rings; rearming resets both headers. Each status record includes the
control owner and fault, Stair and Jump phases, requested actor, control epoch,
and all the entry and detection masks described above. The status header's
`count` and `write_index` delimit valid records; `record_bytes` identifies the
layout. As with the fast ring, a record is complete when equal even
`frame_begin` and `frame_end` values are observed. Status sampling can miss
short-lived conditions between samples. `detect_valid` and its timestamp must
still be checked, and the final stop sample can reflect a Stair reset. The
status schema is version 2.

On `RL_STAIR_STALE`, `stair_stale_reason` is latched and written to both rings,
including a stop frame after a fresh zero-force acknowledgement:

| Bit | Value | Cause |
| --- | --- | --- |
| 0 | 1 | Command link is stale or mode is invalid |
| 1 | 2 | Combined Stair feedback check failed |
| 2 | 4 | Stair pose or kinematic values are non-finite |
| 3 | 8 | Time since the last Stair sample exceeds 10 ms |
| 4 | 16 | One or more joint motors report offline |
| 5 | 32 | Snapshot, motor or IMU validity or age fails the 24 ms freshness check |
| 6 | 64 | Motion observation inputs fail validation |

Bits 4-6 explain bit 1 and can occur together. `stair_stale_sample_gap_ms`
contains the sample gap at the fault even if bit 3 is clear. Fast-record
feedback timestamps help distinguish bit 5. Bit 6 includes finite and range
checks, previous target validity and gravity-vector validation.
