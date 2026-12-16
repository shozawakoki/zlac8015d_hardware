# Independent-wheel current slew experiment

This experimental hardware branch retains the existing independent-wheel PID
and actual-current LESO LADRC. The matching bringup remains
`experiment/wheel-independent-continuous-adrc-pid`.
Default operation retains the configured 20 A/s software current slew limiter.
The explicit opt-in `ZLAC_WHEEL_NO_CURRENT_SLEW=1` is accepted only for the two
independent-wheel continuous modes and disables only that limiter. The
environment is read at initialization, not at runtime.

No change to gains, current amplitude limit, feedback freshness checks,
overspeed latch, PID integral logic, zero-reference control, or CAN encoding.
The startup marker `WHEEL_CURRENT_SLEW_EXPERIMENT_20261216_R1` reports
`software current slew=DISABLED` or `ENABLED`. Existing CSV names are unchanged;
the extra `wheel_current_slew_enabled` column is 0 for bypass, 1 for normal.
Archive previous trial CSVs and keep the startup log and commit hash for each run.

**Safety:** Do not use the experimental bypass for ordinary operation.
An 8 A command can change abruptly, including sign reversal on stopping.
Use independent hardware emergency stop, secure the chassis with wheels off
the ground for initial checks, stop any auto-restart watchdog, and validate
current and velocity response at low speed in a controlled test area before
any increase in test speed. The existing software guards are not a hardware
emergency stop. The physical drive's internal limitations are unchanged.
No physical test is implied by this branch.

Existing run_cmdvel_trial_gps.py and the two controller mode names are
unchanged. Rebuild and source the workspace after switching the hardware
branch, and verify the actual loaded plugin startup marker.
