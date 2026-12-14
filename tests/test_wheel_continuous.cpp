#include "zlac8015d_hardware/wheel_continuous.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>

using zlac8015d_hardware::wheel::Ladrc;
using zlac8015d_hardware::wheel::Pid;

int main()
{
  constexpr double dt = 0.005;
  constexpr double b0 = 18.0;
  constexpr double wc = 5.0;
  constexpr double wo = 40.0;
  constexpr double kp = 0.88;
  constexpr double ki = 1.75;
  constexpr double kd = 0.015;
  constexpr double tau = 0.01;
  constexpr double imax = 8.0;

  {
    Ladrc left;
    Ladrc right;
    // Independent observer states and no open-loop startup floor.
    const auto l = left.step(1.0, 0.0, 0.0, dt, b0, wc, wo);
    const auto r = right.step(0.0, 0.0, 0.0, dt, b0, wc, wo);
    assert(std::isfinite(l) && l > 0.0);
    assert(std::abs(r) < 1.0e-12);
    assert(left.initialized && right.initialized);
    assert(left.z1 == 0.0 && left.z2 == 0.0);
    assert(right.z1 == 0.0 && right.z2 == 0.0);

    // A measured-current disturbance affects only the corresponding wheel.
    left.step(0.0, 0.0, 0.5, dt, b0, wc, wo);
    right.step(0.0, 0.0, 0.0, dt, b0, wc, wo);
    assert(std::abs(left.z1) > 0.0);
    assert(std::abs(right.z1) < 1.0e-12);

    // Stop command does not reset ESO to zero.
    assert(left.initialized && std::isfinite(left.z2));
  }

  {
    Pid left;
    Pid right;
    using Clock = std::chrono::steady_clock;
    auto t = Clock::time_point{} + std::chrono::milliseconds(100);
    const double a = left.step(10.0, 0.0, dt, kp, ki, kd, tau, imax, t);
    const double b = right.step(0.0, 0.0, dt, kp, ki, kd, tau, imax, t);
    assert(std::isfinite(a) && a > 0.0);
    assert(std::abs(b) < 1.0e-12);
    assert(left.integral_error > 0.0 && right.integral_error == 0.0);

    // Zero target keeps PID integrator: no ZERO HOLD and no resetting.
    const double integral_before = left.integral_error;
    left.step(0.0, 0.3, dt, kp, ki, kd, tau, imax, t);
    assert(left.integral_error < integral_before);

    // No new TPDO0 sample => no derivative update; fresh sample => update.
    assert(!left.derivative_updated);
    t += std::chrono::milliseconds(5);
    left.step(0.0, 0.8, dt, kp, ki, kd, tau, imax, t);
    assert(left.derivative_updated);
    assert(std::abs(left.derivative_sample_dt_s - dt) < 1.0e-12);
    assert(left.filtered_derivative > 0.0);

    const double old_d = left.filtered_derivative;
    left.step(0.0, 0.9, dt, kp, ki, kd, tau, imax, t);
    assert(!left.derivative_updated);
    assert(left.filtered_derivative == old_d);

    // Extreme step with fixed current cap prevents unbounded integration.
    Pid limited;
    for (int i = 0; i < 10000; ++i) {
      limited.step(1000.0, 0.0, dt, kp, ki, kd, tau, imax, t);
    }
    assert(ki * limited.integral_error <= imax + 1.0e-12);
  }

  std::cout << "Independent wheel continuous LADRC/PID offline tests passed\n";
  return 0;
}
