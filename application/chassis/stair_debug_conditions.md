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
- `detect_unmet`: `RL_STAIR_DETECT_*` flags for a fresh anchor, braking,
  sustained impact, sample continuity and strong-impact anchor holdover.
  The normal quick path, the strong holdover path, and sustained impact are
  alternatives; their flags do not all have to clear at the same time.
- `impact_evidence_unmet`: `RL_STAIR_IMPACT_*` flags for the four alternative
  pieces of sustained-impact evidence. Any one can satisfy that part.
- `brake_unmet`: `RL_STAIR_BRAKE_*` flags. `RECENT` is the actual 75 ms
  brake latch; the other flags describe the current sample's ability to set
  it, so they can be set while `RECENT` is clear.
- `floor_quiet_unmet` and `floor_rolling_unmet`: `RL_STAIR_FLOOR_*` flags
  for the two alternative ways to establish a floor anchor. The rolling
  duration flag describes the 30 ms accumulated requirement.
- `quick_unmet[0]` and `[1]`: `RL_STAIR_QUICK_*` flags for left and right
  wheel, respectively. `SHOCK` describes the current sample; `LATCH` is the
  retained 25 ms shock event. A current shock is not required on every sample
  after latching. If `RL_STAIR_DETECT_SAMPLE_INTERVAL` is set, quick and shock
  masks are unavailable for that sample.
- `shock_normal_unmet`, `shock_braked_unmet`, `shock_staged_unmet`, and
  `shock_strong_unmet`: `RL_STAIR_SHOCK_*` flags for each wheel and each
  alternative wheel-speed-drop path. These describe the current sample, not
  a previously latched event. The exact thresholds are in `quick_impact()`.
- `holdover_unmet[0]` and `[1]`: `RL_STAIR_HOLDOVER_*` flags for each
  wheel's residual, height and swing checks.

The same masks are recorded in each `g_rl_capture` record with a `stair_`
prefix (schema version 3). Capture runs at the nominal 5 ms control period;
the 128-record ring retains about 0.64 s. `stair_detect_tick_ms` identifies
the detection sample when masks are retained from an earlier cycle. Entry
values can change immediately after a successful transition. On zero force,
the stop record is written and capture freezes; the next non-zero-force mode
automatically rearms and discards the old ring metadata. A fresh zero-force
command resets the Stair state before the stop record, so inspect preceding
records for its last detection masks. Rebuild and flash firmware before use;
binary readers must use the version 3 record layout and `record_bytes`.
