# Wheel motor identification

The firmware waits 3 seconds after startup, then runs a 10-second logarithmic
swept-sine test. The left wheel sweeps 1 to 20 Hz and the right wheel sweeps
20 to 1 Hz, both at 1 N m peak torque.
It stores only the current values in the Ozone-visible `g_wheel_id_live`
structure; it does not buffer samples in STM32 RAM. The MATLAB script accepts
Ozone's `Time` column renamed to `time_s`. If Ozone exports `state`, the script
filters for `state == 1`; otherwise it selects nonzero applied torque and keeps
one row per `firmware_time_ms` value. Use these CSV column names:

`sample_index`, `time_s`, `firmware_time_ms`, `left_omega_rad_s`,
`right_omega_rad_s`, `lwt_applied_nm`, `rwt_applied_nm`.

Also sample `sample_count` and `overrun_count` in Ozone to confirm the control
loop is keeping up. `state` is 0 while waiting, 1 during the 10-second run,
and 2 after the wheel commands are stopped.

Run `identify_wheel_motor('your_export.csv')` in MATLAB. It searches delays
from 0 through 15 ms in 1 ms steps, fits separate left/right equivalent
mechanical parameters using `u = J*alpha + B*omega + Tc*sign(omega)`, and
exports a plot and parameter table beside the input CSV.
Samples at or above +/-50 rad/s are excluded independently for each wheel,
along with a 3-sample margin used by the smoothing and derivative calculation.

The existing chassis current-command limit of +/-8192 remains active; the
capture stores both requested torque and the torque equivalent of the clipped
current command. Fit using the `*_applied_nm` columns.

Parameters are wheel-output equivalent values. They include attached wheel
and transmission effects; they are not bare rotor-only parameters.
