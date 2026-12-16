#ifndef ZLAC8015D_WHEEL_CONTINUOUS_HPP_
#define ZLAC8015D_WHEEL_CONTINUOUS_HPP_

// Experimental independent-wheel current controllers, no ROS or CAN dependency.
// Both are closed loop from startup through a zero-velocity command. Neither
// contains BREAKAWAY, stop ramp, current floor, or ZERO HOLD. Safety guards,
// actual current feedback freshness and current slew limits belong to caller.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace zlac8015d_hardware
{
namespace wheel
{

// Shared output constraint for both independent wheel controllers.
// The experimental bypass omits only the software slew limiter.
inline double limit_current(
  const double raw, const double previous, const double imax,
  const double slew_rate, const double dt, const bool bypass_slew)
{
  const double bounded = std::clamp(raw, -imax, imax);
  if (bypass_slew) {
    return bounded;
  }
  const double di = slew_rate * dt;
  return std::clamp(std::clamp(bounded, previous - di, previous + di), -imax, imax);
}

// Select the known plant input without changing the observer equations.
// previous_command is the previous amplitude-limited software command.
inline double select_eso_current(
  const double measured, const double previous_command, const bool use_command)
{
  return use_command ? previous_command : measured;
}

struct Ladrc
{
  double z1{0.0};  // Estimated wheel angular velocity [rad/s].
  double z2{0.0};  // Estimated total wheel acceleration disturbance [rad/s^2].
  bool initialized{false};

  void reset()
  {
    z1 = 0.0;
    z2 = 0.0;
    initialized = false;
  }

  double step(
    const double reference_rad_s, const double measured_rad_s,
    const double eso_input_current_a, const double dt,
    const double b0, const double wc, const double wo)
  {
    if (!initialized) {
      z1 = measured_rad_s;
      z2 = 0.0;
      initialized = true;
    }
    // First-order LESO with the caller-selected known plant input.
    const double observer_error = measured_rad_s - z1;
    const double z1_dot = z2 + b0 * eso_input_current_a +
      2.0 * wo * observer_error;
    const double z2_dot = wo * wo * observer_error;
    z1 += dt * z1_dot;
    z2 += dt * z2_dot;
    return (wc * (reference_rad_s - z1) - z2) / b0;
  }
};

struct Pid
{
  double integral_error{0.0};       // Integral of wheel speed error [rad].
  double filtered_derivative{0.0};  // Filtered measured wheel acceleration [rad/s^2].
  double previous_measured{0.0};
  std::chrono::steady_clock::time_point previous_sample_time{};
  double derivative_sample_dt_s{0.0};
  bool derivative_updated{false};
  bool initialized{false};

  void reset()
  {
    integral_error = 0.0;
    filtered_derivative = 0.0;
    previous_measured = 0.0;
    previous_sample_time = {};
    derivative_sample_dt_s = 0.0;
    derivative_updated = false;
    initialized = false;
  }

  double step(
    const double reference_rad_s, const double measured_rad_s,
    const double dt, const double kp, const double ki, const double kd,
    const double derivative_tau, const double current_limit,
    const std::chrono::steady_clock::time_point velocity_sample_time)
  {
    derivative_updated = false;
    derivative_sample_dt_s = 0.0;
    if (!initialized) {
      previous_measured = measured_rad_s;
      previous_sample_time = velocity_sample_time;
      initialized = true;
    }
    // Update D only for a new physical TPDO0 sample. The timer is the CAN
    // receive timestamp, not the possibly faster ros2_control write period.
    if (velocity_sample_time != previous_sample_time &&
        velocity_sample_time != std::chrono::steady_clock::time_point{})
    {
      const double sample_dt = std::chrono::duration<double>(
        velocity_sample_time - previous_sample_time).count();
      if (std::isfinite(sample_dt) && sample_dt >= 0.001 && sample_dt <= 0.100) {
        const double alpha = sample_dt / (derivative_tau + sample_dt);
        const double speed_derivative =
          (measured_rad_s - previous_measured) / sample_dt;
        filtered_derivative += alpha * (speed_derivative - filtered_derivative);
        previous_measured = measured_rad_s;
        previous_sample_time = velocity_sample_time;
        derivative_sample_dt_s = sample_dt;
        derivative_updated = true;
      } else if (!std::isfinite(sample_dt) || sample_dt < 0.0 ||
                 sample_dt > 0.100)
      {
        filtered_derivative = 0.0;
        previous_measured = measured_rad_s;
        previous_sample_time = velocity_sample_time;
      }
    }

    const double error = reference_rad_s - measured_rad_s;
    const double proportional = kp * error;
    const double derivative_current = -kd * filtered_derivative;
    const double tentative = proportional + ki * integral_error + derivative_current;
    // Conditional integration prevents actuator-clipping windup. Integrator
    // remains active at zero reference to brake and correct residual speed.
    if (!((tentative >= current_limit && error > 0.0) ||
          (tentative <= -current_limit && error < 0.0)))
    {
      integral_error += error * dt;
      if (ki > 0.0) {
        const double max_integral = current_limit / ki;
        integral_error = std::clamp(integral_error, -max_integral, max_integral);
      }
    }
    return proportional + ki * integral_error + derivative_current;
  }
};

}  // namespace wheel
}  // namespace zlac8015d_hardware

#endif  // ZLAC8015D_WHEEL_CONTINUOUS_HPP_
