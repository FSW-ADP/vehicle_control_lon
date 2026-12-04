#include "speed_controller.hpp"

#include <cmath>

namespace vehicle_control_long
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kKmhToMs = 1.0 / 3.6;

// Vehicle model used by the feedforward
constexpr double kMass = 1600.0;               // [kg]
constexpr double kGravity = 9.81;              // [m/s^2]
constexpr double kRollingResistance = 0.010;   // []
constexpr double kDragCoefficient = 0.26;      // []
constexpr double kFrontalArea = 2.78;          // [m^2]
constexpr double kAirDensity = 1.2;            // [kg/m^3]
constexpr double kMaxEngineTorque = 435.0;     // [Nm]

constexpr double kWeight = kMass * kGravity;                                     // [N]
constexpr double kRollingForce = kWeight * kRollingResistance;                   // [N]
constexpr double kDragFactor = 0.5 * kDragCoefficient * kFrontalArea * kAirDensity;  // [kg/m]

// Slew rates of the feedforward throttle [1/s]
constexpr double kFeedforwardRiseRate = 0.2;
constexpr double kFeedforwardFallRate = -1.0;

// Bandwidth of the first-order filter on the derivative part [rad/s]
constexpr double kDerivativeFilterCoefficient = 100.0;

double saturate(double value, double lower_limit, double upper_limit)
{
  if (value > upper_limit) {
    return upper_limit;
  }
  if (value < lower_limit) {
    return lower_limit;
  }
  return value;
}

/// Distance of `value` to the interval [lower_limit, upper_limit], 0 inside.
double excess(double value, double lower_limit, double upper_limit)
{
  if (value > upper_limit) {
    return value - upper_limit;
  }
  if (value >= lower_limit) {
    return 0.0;
  }
  return value - lower_limit;
}

int sign(double value)
{
  return (value > 0.0) - (value < 0.0);
}

}  // namespace

constexpr double SpeedController::kSampleTime;

double SpeedController::Pid::update(
  double error, const PidGains & gains, double lower_limit, double upper_limit)
{
  const double derivative =
    (gains.kd * error - derivative_filter_) * kDerivativeFilterCoefficient;
  const double output = (error + integrator_ + derivative) * gains.kp;

  // Anti-windup: stop integrating while the output is saturated and the
  // integrator would drive it even further into saturation.
  const double overshoot = excess(output, lower_limit, upper_limit);
  double integrand = gains.ki * error;
  const bool same_direction = sign(overshoot) == sign(integrand);
  const bool winds_up = (gains.kp > 0.0) ? same_direction : !same_direction;
  if (overshoot != 0.0 && winds_up) {
    integrand = 0.0;
  }

  integrator_ += kSampleTime * integrand;
  derivative_filter_ += kSampleTime * derivative;
  return output;
}

void SpeedController::Pid::reset()
{
  integrator_ = 0.0;
  derivative_filter_ = 0.0;
}

void SpeedController::initialize()
{
  has_last_velocity_ = false;
  pid_reset_pending_ = false;
}

double SpeedController::feedforward(double setpoint_velocity)
{
  const double pitch = kDegToRad * in.pitch;
  const double setpoint_ms = kKmhToMs * setpoint_velocity;
  const double velocity_ms = kKmhToMs * in.act_velocity;

  double acceleration = 0.0;
  if (has_last_velocity_) {
    acceleration = (velocity_ms - last_velocity_) / kSampleTime;
  }
  last_velocity_ = velocity_ms;
  has_last_velocity_ = true;

  // Driving resistance: rolling + slope + air drag + acceleration
  const double force =
    ((kRollingForce * std::cos(pitch) + kWeight * std::sin(pitch)) +
    setpoint_ms * setpoint_ms * kDragFactor) + kMass * acceleration;

  // Engine torque = power / angular velocity
  const double torque =
    saturate(force * setpoint_ms / (2.0 * kPi * in.rps), 0.0, kMaxEngineTorque);

  double throttle = 0.0;
  if (force > 0.0 && !(in.act_velocity > setpoint_velocity)) {
    throttle = torque * (1.0 / kMaxEngineTorque);
  }

  limited_feedforward_ += saturate(
    throttle - limited_feedforward_,
    kFeedforwardFallRate * kSampleTime, kFeedforwardRiseRate * kSampleTime);
  return limited_feedforward_;
}

void SpeedController::step()
{
  // Slew-rate limited target velocity. The rise limit takes precedence.
  double delta = in.target_velocity - limited_target_;
  const double max_rise = in.upper_rate * kSampleTime;
  if (delta > max_rise) {
    delta = max_rise;
  } else {
    const double max_fall = in.lower_rate * kSampleTime;
    if (delta < max_fall) {
      delta = max_fall;
    }
  }
  limited_target_ += delta;

  // Without valid rates the target is used directly.
  const bool rates_valid = in.upper_rate != 0.0 && in.lower_rate != 0.0;
  const double setpoint = rates_valid ? limited_target_ : in.target_velocity;
  const double error = setpoint - in.act_velocity;

  if (pid_reset_pending_) {
    brake_pid_.reset();
    throttle_pid_.reset();
  }

  const double brake = -saturate(brake_pid_.update(error, brake_gains, -1.0, 0.0), -1.0, 0.0);
  const double throttle = saturate(throttle_pid_.update(error, throttle_gains, 0.0, 1.0), 0.0, 1.0);
  const double throttle_feedforward = feedforward(setpoint);
  const bool brake_active = brake > 0.0;

  out.brake_percentage = brake;
  if (brake_active) {
    out.throttle_percentage = 0.0;
  } else {
    // The feedforward needs a running engine.
    out.throttle_percentage =
      saturate(throttle + (in.rps > 0.0 ? throttle_feedforward : 0.0), 0.0, 1.0);
  }
  out.setpoint_velocity = setpoint;

  pid_reset_pending_ = (brake_active != brake_was_active_) || in.external_reset;
  brake_was_active_ = brake_active;
}

}  // namespace vehicle_control_long
