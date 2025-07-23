//! A proportional-integral-derivative (PID) controller library.
//!
//! See [Pid] for the adjustable controller itself, as well as [ControlOutput] for the outputs and weights which you can use after setting up your controller. Follow the complete example below to setup your first controller!
//!
//! # Example
//!
//! ```rust
//! use pid::Pid;
//!
//! // Create a new proportional-only PID controller with a setpoint of 15
//! let mut pid = Pid::new(15.0, 100.0);
//! pid.p(10.0, 100.0);
//!
//! // Input a measurement with an error of 5.0 from our setpoint
//! let output = pid.next_control_output(10.0);
//!
//! // Show that the error is correct by multiplying by our kp
//! assert_eq!(output.output, 50.0); // <--
//! assert_eq!(output.p, 50.0);
//!
//! // It won't change on repeat; the controller is proportional-only
//! let output = pid.next_control_output(10.0);
//! assert_eq!(output.output, 50.0); // <--
//! assert_eq!(output.p, 50.0);
//!
//! // Add a new integral term to the controller and input again
//! pid.i(1.0, 100.0);
//! let output = pid.next_control_output(10.0);
//!
//! // Now that the integral makes the controller stateful, it will change
//! assert_eq!(output.output, 55.0); // <--
//! assert_eq!(output.p, 50.0);
//! assert_eq!(output.i, 5.0);
//!
//! // Add our final derivative term and match our setpoint target
//! pid.d(2.0, 100.0);
//! let output = pid.next_control_output(15.0);
//!
//! // The output will now say to go down due to the derivative
//! assert_eq!(output.output, -5.0); // <--
//! assert_eq!(output.p, 0.0);
//! assert_eq!(output.i, 5.0);
//! assert_eq!(output.d, -10.0);
//! ```
#![no_std]

mod limit;
mod number;

pub use limit::Limit;
pub use number::Number;


#[cfg(feature = "serde")]
use serde::{Deserialize, Serialize};

/// Adjustable proportional-integral-derivative (PID) controller.
///
/// # Examples
///
/// This controller provides a builder pattern interface which allows you to pick-and-choose which PID inputs you'd like to use during operation. Here's what a basic proportional-only controller could look like:
///
/// ```rust
/// use pid::Pid;
///
/// // Create limited controller
/// let mut p_controller = Pid::new(15.0, 100.0);
/// p_controller.p(10.0, 100.0);
///
/// // Get first output
/// let p_output = p_controller.next_control_output(400.0);
/// ```
///
/// This controller would give you set a proportional controller to `10.0` with a target of `15.0` and an output limit of `100.0` per [output](Self::next_control_output) iteration. The same controller with a full PID system built in looks like:
///
/// ```rust
/// use pid::Pid;
///
/// // Create full PID controller
/// let mut full_controller = Pid::new(15.0, 100.0);
/// full_controller.p(10.0, 100.0).i(4.5, 100.0).d(0.25, 100.0);
///
/// // Get first output
/// let full_output = full_controller.next_control_output(400.0);
/// ```
///
/// This [`next_control_output`](Self::next_control_output) method is what's used to input new values into the controller to tell it what the current state of the system is. In the examples above it's only being used once, but realistically this will be a hot method. Please see [ControlOutput] for examples of how to handle these outputs; it's quite straight forward and mirrors the values of this structure in some ways.
///
/// The last item of note is that these [`p`](Self::p()), [`i`](Self::i()), and [`d`](Self::d()) methods can be used *during* operation which lets you add and/or modify these controller values if need be.
///
/// # Type Warning
///
/// [Number] is abstract and can be used with anything from a [i32] to an [i128] (as well as user-defined types). Because of this, very small types might overflow during calculation in [`next_control_output`](Self::next_control_output). You probably don't want to use [i8] or user-defined types around that size so keep that in mind when designing your controller.
#[derive(Clone, Copy, Eq, PartialEq)]
#[cfg_attr(feature = "serde", derive(Deserialize, Serialize))]
pub struct Pid<T: Number> {
    /// Ideal setpoint to strive for.
    pub setpoint: T,
    /// Defines the overall output filter limit.
    pub output_limit: Limit<T>,
    /// Proportional gain.
    pub kp: T,
    /// Integral gain.
    pub ki: T,
    /// Derivative gain.
    pub kd: T,
    /// Limiter for the proportional term: `p_limit.min <= P <= p_limit.max`.
    pub p_limit: Limit<T>,
    /// Limiter for the integral term: `i_limit.min <= I <= i_limit.max`.
    pub i_limit: Limit<T>,
    /// Limiter for the derivative term: `d_limit.min <= D <= d_limit.max`.
    pub d_limit: Limit<T>,
    /// Last calculated integral value if [Pid::ki] is used.
    integral_term: T,
    /// Previously found measurement whilst using the [Pid::next_control_output] method.
    prev_measurement: Option<T>,
    /// Optional integral windup protection strategy.
    pub integral_windup_protection: Option<IntegralWindupProtection>,
}

/// Output of [controller iterations](Pid::next_control_output) with weights
///
/// # Example
///
/// This structure is simple to use and features three weights: [p](Self::p), [i](Self::i), and [d](Self::d). These can be used to figure out how much each term from [Pid] contributed to the final [output](Self::output) value which should be taken as the final controller output for this iteration:
///
/// ```rust
/// use pid::{Pid, ControlOutput};
///
/// // Setup controller
/// let mut pid = Pid::new(15.0, 100.0);
/// pid.p(10.0, 100.0).i(1.0, 100.0).d(2.0, 100.0);
///
/// // Input an example value and get a report for an output iteration
/// let output = pid.next_control_output(26.2456);
/// println!("P: {}\nI: {}\nD: {}\nFinal Output: {}", output.p, output.i, output.d, output.output);
/// ```
#[derive(Debug, PartialEq, Eq)]
pub struct ControlOutput<T: Number> {
    /// Contribution of the P term to the output.
    pub p: T,
    /// Contribution of the I term to the output.
    ///
    /// This integral term is equal to `sum[error(t) * ki(t)] (for all t)`
    pub i: T,
    /// Contribution of the D term to the output.
    pub d: T,
    /// Output of the PID controller.
    pub output: T,
}

/// Advanced integral windup protection strategies for the PID controller.
/// This is used to prevent the integral term from accumulating excessively when the output is saturated or when the error is large for extended periods of time.
/// This can help to prevent overshoot and oscillations in the control output.
/// Note that the integral term limit is still applied in all cases, so the integral term will not exceed the defined limit.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum IntegralWindupProtection {
    /// Conditional Integration, or clamping, is a strategy that only integrates the error when the output is within the output limit.
    /// If the output is saturated, i.e. beyond the output limit, the integral term will not be updated.
    /// This helps to prevent integral windup in cases where the output is saturated for extended periods of time.
    ConditionalIntegration,
}

impl<T> Pid<T>
where
    T: Number,
{
    /// Creates a new controller with the target setpoint and the output limit
    ///
    /// To set your P, I, and D terms into this controller, please use the following builder methods:
    /// - [Self::p()]: Proportional term setting
    /// - [Self::i()]: Integral term setting
    /// - [Self::d()]: Derivative term setting
    pub fn new(setpoint: impl Into<T>, output_limit: impl Into<Limit<T>>) -> Self {
        Self {
            setpoint: setpoint.into(),
            output_limit: output_limit.into(),
            kp: T::zero(),
            ki: T::zero(),
            kd: T::zero(),
            p_limit: Limit::<T>::zero(),
            i_limit: Limit::<T>::zero(),
            d_limit: Limit::<T>::zero(),
            integral_term: T::zero(),
            prev_measurement: None,
            integral_windup_protection: None,
        }
    }

    /// Sets the [Self::p] term for this controller.
    pub fn p(&mut self, gain: impl Into<T>, limit: impl Into<Limit<T>>) -> &mut Self {
        self.kp = gain.into();
        // Note that if limit is a number, it will be converted to a symmetric limit.
        self.p_limit = limit.into();
        self
    }

    /// Sets the [Self::i] term for this controller.
    pub fn i(&mut self, gain: impl Into<T>, limit: impl Into<Limit<T>>) -> &mut Self {
        self.ki = gain.into();
        // Note that if limit is a number, it will be converted to a symmetric limit.
        self.i_limit = limit.into();
        self
    }

    /// Sets the [Self::d] term for this controller.
    pub fn d(&mut self, gain: impl Into<T>, limit: impl Into<Limit<T>>) -> &mut Self {
        self.kd = gain.into();
        // Note that if limit is a number, it will be converted to a symmetric limit.
        self.d_limit = limit.into();
        self
    }

    /// Sets the [Pid::setpoint] to target for this controller.
    pub fn setpoint(&mut self, setpoint: impl Into<T>) -> &mut Self {
        self.setpoint = setpoint.into();
        self
    }

    /// Sets the integral windup protection strategy for this controller.
    pub fn windup_protection(
        &mut self,
        strategy: IntegralWindupProtection,
    ) -> &mut Self {
        self.integral_windup_protection = Some(strategy);
        self
    }

    /// Given a new measurement, calculates the next [control output](ControlOutput).
    ///
    /// # Panics
    ///
    /// - If a setpoint has not been set via `update_setpoint()`.
    pub fn next_control_output(&mut self, measurement: T) -> ControlOutput<T> {
        // Calculate the error between the ideal setpoint and the current
        // measurement to compare against
        let error = self.setpoint - measurement;

        // Calculate the proportional term and limit to it's individual limit
        let p_unbounded = error * self.kp;
        let p = self.p_limit.apply(p_unbounded);

        // Mitigate derivative kick: Use the derivative of the measurement
        // rather than the derivative of the error.
        let d_unbounded = -match self.prev_measurement.as_ref() {
            Some(prev_measurement) => measurement - *prev_measurement,
            None => T::zero(),
        } * self.kd;
        self.prev_measurement = Some(measurement);
        let d = self.d_limit.apply(d_unbounded);

        // Update the integral term based on the windup protection strategy.
        // If no windup protection is set, we simply integrate the error.
        match self.integral_windup_protection {
            None => {
                // Mitigate output jumps when ki(t) != ki(t-1).
                // While it's standard to use an error_integral that's a running sum of
                // just the error (no ki), because we support ki changing dynamically,
                // we store the entire term so that we don't need to remember previous
                // ki values.
                self.integral_term = self.integral_term + error * self.ki;
                // Limit the integral term to the defined limit
                self.integral_term = self.i_limit.apply(self.integral_term);
            }
            Some(IntegralWindupProtection::ConditionalIntegration) => {
                // We need to check if the output is saturated before updating the integral term.
                let provisional_output = p + self.integral_term + d;
                let integral_increment = error * self.ki;
                let should_update_integral = if provisional_output >= self.output_limit.max {
                    // The output is saturated high, so we freeze the integral term to prevent windup.
                    // Updates are only allowed if they decrease the integral term.
                    integral_increment.is_negative()
                } else if provisional_output <= self.output_limit.min {
                    // The output is saturated low, so we freeze the integral term to prevent windup.
                    // Updates are only allowed if they increase the integral term.
                    integral_increment.is_positive()
                } else {
                    // The output is not saturated, we can safely update the integral term.
                    true
                };
                
                if should_update_integral {
                    self.integral_term = self.integral_term + integral_increment;
                    self.integral_term = self.i_limit.apply(self.integral_term);
                }
            }
        }

        // Calculate the final output by adding together the PID terms, then
        // apply the final defined output limit
        let output = p + self.integral_term + d;
        let output = self.output_limit.apply(output);

        // Return the individual term's contributions and the final output
        ControlOutput {
            p,
            i: self.integral_term,
            d,
            output,
        }
    }

    /// Resets the integral term back to zero, this may drastically change the
    /// control output.
    pub fn reset_integral_term(&mut self) {
        self.integral_term = T::zero();
    }

    /// Set integral term to custom value.
    /// This may drastically change the control output.
    /// Use this to return the PID controller to a previous state after an interruption or crash.
    pub fn set_integral_term(&mut self, integral_term: impl Into<T>) -> &mut Self {
        self.integral_term = integral_term.into();
        self
    }

    /// Get the integral term.
    pub fn get_integral_term(&self) -> T {
        self.integral_term
    }
}


#[cfg(test)]
mod tests {
    use super::Pid;
    use crate::{ControlOutput, Limit};
    use crate::IntegralWindupProtection;

    /// Proportional-only controller operation and limits
    #[test]
    fn proportional() {
        let mut pid = Pid::new(10.0, 100.0);
        pid.p(2.0, 100.0).i(0.0, 100.0).d(0.0, 100.0);
        assert_eq!(pid.setpoint, 10.0);

        // Test simple proportional
        assert_eq!(pid.next_control_output(0.0).output, 20.0);

        // Test proportional limit
        pid.p_limit = 10.0.into();
        assert_eq!(pid.next_control_output(0.0).output, 10.0);
    }

    /// Derivative-only controller operation and limits
    #[test]
    fn derivative() {
        let mut pid = Pid::new(10.0, 100.0);
        pid.p(0.0, 100.0).i(0.0, 100.0).d(2.0, 100.0);

        // Test that there's no derivative since it's the first measurement
        assert_eq!(pid.next_control_output(0.0).output, 0.0);

        // Test that there's now a derivative
        assert_eq!(pid.next_control_output(5.0).output, -10.0);

        // Test derivative limit
        pid.d_limit = 5.0.into();
        assert_eq!(pid.next_control_output(10.0).output, -5.0);
    }

    /// Integral-only controller operation and limits
    #[test]
    fn integral() {
        let mut pid = Pid::new(10.0, 100.0);
        pid.p(0.0, 100.0).i(2.0, 100.0).d(0.0, 100.0);

        // Test basic integration
        assert_eq!(pid.next_control_output(0.0).output, 20.0);
        assert_eq!(pid.next_control_output(0.0).output, 40.0);
        assert_eq!(pid.next_control_output(5.0).output, 50.0);

        // Test limit
        pid.i_limit = 50.0.into();
        assert_eq!(pid.next_control_output(5.0).output, 50.0);
        // Test that limit doesn't impede reversal of error integral
        assert_eq!(pid.next_control_output(15.0).output, 40.0);

        // Test that error integral accumulates negative values
        let mut pid2 = Pid::new(-10.0, 100.0);
        pid2.p(0.0, 100.0).i(2.0, 100.0).d(0.0, 100.0);
        assert_eq!(pid2.next_control_output(0.0).output, -20.0);
        assert_eq!(pid2.next_control_output(0.0).output, -40.0);

        pid2.i_limit = 50.0.into();
        assert_eq!(pid2.next_control_output(-5.0).output, -50.0);
        // Test that limit doesn't impede reversal of error integral
        assert_eq!(pid2.next_control_output(-15.0).output, -40.0);
    }

    /// Checks that a full PID controller's symmetrical limits work properly through multiple output iterations
    #[test]
    fn output_limit() {
        let mut pid = Pid::new(10.0, 1.0);
        pid.p(1.0, 100.0).i(0.0, 100.0).d(0.0, 100.0);

        let out = pid.next_control_output(0.0);
        assert_eq!(out.p, 10.0); // 1.0 * 10.0
        assert_eq!(out.output, 1.0);

        let out = pid.next_control_output(20.0);
        assert_eq!(out.p, -10.0); // 1.0 * (10.0 - 20.0)
        assert_eq!(out.output, -1.0);
    }

    /// Checks that a full PID controller's asymmetrical limits work properly through multiple output iterations
    #[test]
    fn output_limit_asymmetrical() {
        let mut pid = Pid::new(10.0, Limit::from_zero(1.0));
        pid.p(1.0, 100.0)
           .i(0.0, 100.0)
           .d(0.0, 100.0);

        let out = pid.next_control_output(0.0);
        assert_eq!(out.p, 10.0); // 1.0 * 10.0
        assert_eq!(out.output, 1.0);

        let out = pid.next_control_output(20.0);
        assert_eq!(out.p, -10.0); // 1.0 * (10.0 - 20.0)
        assert_eq!(out.output, 0.0);

        // Modify PID to clamp P as well
        pid.p_limit = Limit::from_zero(100.0);
        let out = pid.next_control_output(20.0);
        assert_eq!(out.p, 0.0); // clamped
        assert_eq!(out.output, 0.0);
    }

    /// Combined PID operation
    #[test]
    fn pid() {
        let mut pid = Pid::new(10.0, 100.0);
        pid.p(1.0, 100.0).i(0.1, 100.0).d(1.0, 100.0);

        let out = pid.next_control_output(0.0);
        assert_eq!(out.p, 10.0); // 1.0 * 10.0
        assert_eq!(out.i, 1.0); // 0.1 * 10.0
        assert_eq!(out.d, 0.0); // -(1.0 * 0.0)
        assert_eq!(out.output, 11.0);

        let out = pid.next_control_output(5.0);
        assert_eq!(out.p, 5.0); // 1.0 * 5.0
        assert_eq!(out.i, 1.5); // 0.1 * (10.0 + 5.0)
        assert_eq!(out.d, -5.0); // -(1.0 * 5.0)
        assert_eq!(out.output, 1.5);

        let out = pid.next_control_output(11.0);
        assert_eq!(out.p, -1.0); // 1.0 * -1.0
        assert_eq!(out.i, 1.4); // 0.1 * (10.0 + 5.0 - 1)
        assert_eq!(out.d, -6.0); // -(1.0 * 6.0)
        assert_eq!(out.output, -5.6);

        let out = pid.next_control_output(10.0);
        assert_eq!(out.p, 0.0); // 1.0 * 0.0
        assert_eq!(out.i, 1.4); // 0.1 * (10.0 + 5.0 - 1.0 + 0.0)
        assert_eq!(out.d, 1.0); // -(1.0 * -1.0)
        assert_eq!(out.output, 2.4);
    }

    // NOTE: use for new test in future: /// Full PID operation with mixed float checking to make sure they're equal
    /// PID operation with zero'd values, checking to see if different floats equal each other
    #[test]
    fn floats_zeros() {
        let mut pid_f32 = Pid::new(10.0f32, 100.0);
        pid_f32.p(0.0, 100.0).i(0.0, 100.0).d(0.0, 100.0);

        let mut pid_f64 = Pid::new(10.0, 100.0f64);
        pid_f64.p(0.0, 100.0).i(0.0, 100.0).d(0.0, 100.0);

        for _ in 0..5 {
            assert_eq!(
                pid_f32.next_control_output(0.0).output,
                pid_f64.next_control_output(0.0).output as f32
            );
        }
    }

    /// Full PID operation with mixed signed integer checking to make sure they're equal
    /// PID operation with zero'd values, checking to see if different floats equal each other
    #[test]
    fn signed_integers() {
        let mut pid_i8 = Pid::new(10i8, 100);
        pid_i8.p(0, 100).i(0, 100).d(0, 100);

        let mut pid_i16 = Pid::new(10i16, 100i16);
        pid_i16.p(0i16, 100i16).i(0i16, 100i16).d(0i16, 100i16);

        let mut pid_i32 = Pid::new(10i32, 100);
        pid_i32.p(0, 100).i(0, 100).d(0, 100);

        let mut pid_i64 = Pid::new(10i64, 100);
        pid_i64.p(0, 100).i(0, 100).d(0, 100);

        let mut pid_i128 = Pid::new(10i128, 100);
        pid_i128.p(0, 100).i(0, 100).d(0, 100);

        for _ in 0..5 {
            assert_eq!(
                pid_i8.next_control_output(0i8).output as i16,
                pid_i16.next_control_output(0i16).output,
            );

            assert_eq!(
                pid_i16.next_control_output(0i16).output as i32,
                pid_i32.next_control_output(0i32).output,
            );

            assert_eq!(
                pid_i32.next_control_output(0i32).output as i64,
                pid_i64.next_control_output(0i64).output
            );

            assert_eq!(
                pid_i64.next_control_output(0i64).output as i128,
                pid_i128.next_control_output(0i128).output
            );
        }
    }

    #[test]
    fn float_match_integers() {
        let mut pid_i32 = Pid::new(10i32, 100);
        pid_i32.p(0, 100).i(0, 100).d(0, 100);

        let mut pid_f32 = Pid::new(10.0f32, 100.0);
        pid_f32.p(0.0, 100.0).i(0.0, 100.0).d(0.0, 100.0);

        for _ in 0..5 {
            assert_eq!(
                pid_i32.next_control_output(0i32).output as f32,
                pid_f32.next_control_output(0f32).output
            );
        }
    }

    /// See if the controller can properly target to the setpoint after 2 output iterations
    #[test]
    fn setpoint() {
        let mut pid = Pid::new(10.0, 100.0);
        pid.p(1.0, 100.0).i(0.1, 100.0).d(1.0, 100.0);

        let out = pid.next_control_output(0.0);
        assert_eq!(out.p, 10.0); // 1.0 * 10.0
        assert_eq!(out.i, 1.0); // 0.1 * 10.0
        assert_eq!(out.d, 0.0); // -(1.0 * 0.0)
        assert_eq!(out.output, 11.0);

        pid.setpoint(0.0);

        assert_eq!(
            pid.next_control_output(0.0),
            ControlOutput {
                p: 0.0,
                i: 1.0,
                d: -0.0,
                output: 1.0
            }
        );
    }

    /// Make sure negative limits don't break the controller
    #[test]
    fn negative_limits() {
        let mut pid = Pid::new(10.0f32, -10.0);
        pid.p(1.0, -50.0).i(1.0, -50.0).d(1.0, -50.0);

        let out = pid.next_control_output(0.0);
        assert_eq!(out.p, 10.0);
        assert_eq!(out.i, 10.0);
        assert_eq!(out.d, 0.0);
        assert_eq!(out.output, 10.0);
    }

    /// Test that integral windup protection prevents accumulation when saturated
    #[test]
    fn test_conditional_integration_prevents_windup() {
        let mut pid = Pid::new(10.0, 20.0); // setpoint=100, output_limit=10
        pid.p(1.2, 20.0)
           .i(0.5, 20.0)
           .d(0.0, 20.0)
           .windup_protection(IntegralWindupProtection::ConditionalIntegration);

        // First iteration: large error should saturate output
        let out1 = pid.next_control_output(0.0); // error = 100
        assert_eq!(out1.p, 12.0); 
        assert_eq!(out1.i, 5.0); 
        assert_eq!(out1.output, 17.0); // not saturated yet

        // Second iteration: integral can increase again
        let out2 = pid.next_control_output(0.0);
        assert_eq!(out2.i, 10.0);
        assert_eq!(out2.output, 20.0); // now saturated

        // Third iteration: integral should not increase further
        let out3 = pid.next_control_output(0.0);
        assert_eq!(out3.i, 10.0); // no increase

        // Fourth iteration: integral should not increase further
        let out4 = pid.next_control_output(0.0);
        assert_eq!(out4.i, 10.0); // still no increase
    }

    /// Test that integral can decrease when error reverses
    #[test]
    fn test_conditional_integration_allows_recovery() {
        let mut pid = Pid::new(10.0, 20.0);
        pid.p(1.0, 20.0)
           .i(0.5, 20.0)
           .d(0.0, 20.0)
           .windup_protection(IntegralWindupProtection::ConditionalIntegration);

        // Build up integral term
        pid.next_control_output(0.0); // error = 10, integral = 5
        let out1 = pid.next_control_output(0.0); // error = 10, integral += 5
        assert_eq!(out1.i, 10.0);
        assert_eq!(out1.output, 20.0); // saturated

        // Now overshoot the setpoint - integral should decrease
        let out2 = pid.next_control_output(20.0); // error = -10, integral -= 5
        assert!(out2.i < 10.0); // Should decrease
        assert_eq!(out2.i, 5.0); // 50 + (-10 * 0.5)

        // Decrease to saturated low
        let out3 = pid.next_control_output(20.0); // error = -10, integral -= 5
        assert_eq!(out3.i , 0.0);
        let out4 = pid.next_control_output(20.0); // error = -10, integral -= 5
        assert_eq!(out4.i , -5.0);
        assert_eq!(out4.output, -15.0);
        let out5 = pid.next_control_output(20.0); // error = -10, integral -= 5
        assert_eq!(out5.i , -10.0);
        assert_eq!(out5.output, -20.0); // saturated low

        // Now the integral term should not decrease
        let out6 = pid.next_control_output(30.0); // error = -20, integral -= 10
        assert_eq!(out6.i, -10.0); // stays at -10.
        assert_eq!(out6.output, -20.0); // still saturated low

        // Now reverse the error again
        let out7 = pid.next_control_output(0.0); // error = 10, integral += 5
        assert_eq!(out7.i, -5.0); // should increase again
        assert_eq!(out7.output, 5.0); // not saturated

    }

}
