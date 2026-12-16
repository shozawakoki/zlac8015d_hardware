# Independent-wheel commanded-current ESO experiment

Based on the independent-wheel current-slew experiment. The matching bringup
branch remains `experiment/wheel-independent-continuous-adrc-pid`.

- `ZLAC_WHEEL_NO_CURRENT_SLEW=1` selects the existing software slew bypass for
  both independent controllers. The default retains the configured rate limit.
- `ZLAC_WHEEL_ESO_USE_COMMAND=1` selects the previous control cycle's limited
  software current command as the known ESO input for independent LADRC only.
  Default remains TPDO1 measured current. The option is read at startup.
- Existing mode names are retained for recorder compatibility, even when the
  LADRC mode name contains "actual_current". Check the new startup marker
  `WHEEL_COMMAND_ESO_EXPERIMENT_20261216_R1` and CSV metadata for actual source.
- Current amplitude cap remains ±8 A as configured in the matching URDF and
  simulation parameter file (Imax=8); overspeed latch, feedback freshness,
  actual current logging, and CAN encoding remain unchanged.
- Gains, controller and LESO integration, PID algorithm and stop behavior are
  unchanged. The known observer input is the previous software command before
  milliamp quantization, not the current cycle's raw request. No artificial
  plant delay is introduced. The hardware's current dynamics still exist.

## Logging

Keep the existing CSV paths so the trial recorder continues to locate them.
For independent LADRC, `eso_input_current_left_A` and right record the actual
observer input for that cycle (NaN when no ESO update occurred).
`wheel_eso_uses_command` is 1 for command input and 0 for measured current.
`wheel_current_slew_enabled` is 0 for bypass and 1 for ordinary operation.
Actual-current columns remain unchanged. Archive older CSV files and preserve
startup logs and the Git commit for each trial.

## Safety and verification

The default retains both original input protections and measured-current ESO.
An experimental slew bypass can cause abrupt current changes. Keep the
amplitude cap and all existing guards; use an independent physical E-stop,
secure the robot with wheels off the ground first, stop the auto-restart
watchdog, and validate low-speed start/stop and measured currents in a
controlled area before any increase in speed. Do not use this experimental
branch for ordinary operation. No physical robot validation is implied.

The offline controller test includes input-source selection and previous
command initialization checks. Run the existing colcon test target before
using the hardware.
