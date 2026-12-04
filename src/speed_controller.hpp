#ifndef VEHICLE_CONTROL_LONG_SPEED_CONTROLLER_HPP_
#define VEHICLE_CONTROL_LONG_SPEED_CONTROLLER_HPP_

namespace vehicle_control_long
{

/// Longitudinal speed controller for a car.
///
/// Structure:
///   1. The target velocity is slew-rate limited (rates given by the caller).
///   2. Two PID controllers work on the velocity error, one for the throttle
///      (output 0..1) and one for the brake (output -1..0, published as 0..1).
///      Both use integrator clamping as anti-windup.
///   3. A feedforward term estimates the throttle needed to overcome the
///      driving resistances (rolling, slope, air drag, acceleration).
///   4. The throttle is forced to zero while the brake is active. Whenever the
///      controller switches between throttle and brake, or an external reset is
///      requested, the PID states are cleared in the following step.
///
/// step() must be called with a fixed period of kSampleTime seconds.
class SpeedController
{
  public:
    /// Controller sample time in seconds.
    static constexpr double kSampleTime = 0.02;

    struct Inputs
    {
        double target_velocity = 0.0; ///< desired velocity [km/h]
        double act_velocity = 0.0;    ///< measured velocity [km/h]
        double upper_rate = 0.0;      ///< max. rise of the setpoint [km/h per s], >= 0
        double lower_rate = 0.0;      ///< max. fall of the setpoint [km/h per s], <= 0
        double pitch = 0.0;           ///< road/vehicle pitch angle [deg]
        double rps = 0.0;             ///< engine speed [revolutions per second]
        bool external_reset = false;  ///< request a reset of the PID states
    };

    struct Outputs
    {
        double throttle_percentage = 0.0; ///< throttle command, 0..1
        double brake_percentage = 0.0;    ///< brake command, 0..1
        double setpoint_velocity = 0.0;   ///< velocity setpoint actually used [km/h]
    };

    struct PidGains
    {
        double kp;
        double ki;
        double kd;
    };

    /// PID gains (ideal form: u = kp * (e + ki * integral(e) + kd * de/dt)).
    PidGains throttle_gains{0.095, 0.0, 0.0};
    PidGains brake_gains{0.11, 0.0, 0.0};

    Inputs in;
    Outputs out;

    /// Re-arms the controller: the acceleration estimate starts from scratch and
    /// a pending PID reset is dropped. Integrator and rate limiter states are
    /// kept.
    void initialize();

    /// Computes `out` from `in` and advances the controller by one sample.
    void step();

  private:
    /// PID controller in ideal form with a filtered derivative and integrator
    /// clamping. Returns the unsaturated controller output.
    class Pid
    {
      public:
        double update(double error, const PidGains &gains, double lower_limit, double upper_limit);
        void reset();

      private:
        double integrator_ = 0.0;
        double derivative_filter_ = 0.0;
    };

    double feedforward(double setpoint_velocity);

    Pid throttle_pid_;
    Pid brake_pid_;

    double limited_target_ = 0.0;      ///< state of the setpoint rate limiter [km/h]
    double limited_feedforward_ = 0.0; ///< state of the feedforward rate limiter
    double last_velocity_ = 0.0;       ///< previous measured velocity [m/s]
    bool has_last_velocity_ = false;
    bool brake_was_active_ = false;
    bool pid_reset_pending_ = false;
};

} // namespace vehicle_control_long

#endif // VEHICLE_CONTROL_LONG_SPEED_CONTROLLER_HPP_
