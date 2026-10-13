# Wheel motor identification

The firmware waits 3 seconds after startup, then runs the PRBS test for 10 seconds.
It stores only the current values in the Ozone-visible `g_wheel_id_live`
structure; it does not buffer samples in STM32 RAM. Configure Ozone to sample
the structure's scalar fields at 1 kHz, then export the rows where `state` is 1
as CSV with these column names:

`state`, `time_ms`, `lwt_command_nm`, `rwt_command_nm`, `lwt_applied_nm`,
`rwt_applied_nm`, `left_omega_rad_s`, `right_omega_rad_s`.

Also sample `sample_count` and `overrun_count` in Ozone to confirm the control
loop is keeping up. `state` is 0 while waiting, 1 during the 10-second run,
and 2 after the wheel commands are stopped.

Run `identify_wheel_motor('your_export.csv')` in MATLAB. It searches delays
from 0 through 4 ms in 1 ms steps, fits separate left/right equivalent
mechanical parameters using `u = J*alpha + B*omega + Tc*sign(omega)`, and
exports a plot and parameter table beside the input CSV.

The requested torque sequence is +/-3.5 N m with independent 50 ms PRBS
holds. The existing chassis current-command limit of +/-8192 remains active;
the capture stores both requested torque and the torque equivalent of the
clipped current command. Fit using the `*_applied_nm` columns.

Parameters are wheel-output equivalent values. They include attached wheel
and transmission effects; they are not bare rotor-only parameters.
