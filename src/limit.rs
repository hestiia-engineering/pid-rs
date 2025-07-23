use crate::Number;

/// A structure to define min and max for PID outputs.
#[derive(Debug, Clone, Copy, Eq, PartialEq)]
pub struct Limit<T: Number> {
    pub min: T,
    pub max: T,
}

impl<T: Number> Limit<T> {
    /// Creates a new limit symmetric around zero.
    ///
    /// # Example
    ///
    /// ```rust
    /// use pid::Limit;
    ///
    /// let limit = Limit::symmetric(100.0);
    /// assert_eq!(limit.min, -100.0);
    /// assert_eq!(limit.max, 100.0);
    /// ```
    pub fn symmetric(limit: T) -> Self {
        Self {
            min: -limit.abs(),
            max: limit.abs(),
        }
    }

    /// Creates a new limit from 0 to the specified value.
    /// # Example
    /// ```rust
    /// use pid::Limit;
    /// let limit = Limit::from_zero(100.0);
    /// assert_eq!(limit.min, 0.0);
    /// assert_eq!(limit.max, 100.0);
    /// ```
    pub fn from_zero(limit: T) -> Self {
        Self {
            min: T::zero(),
            max: limit
        }
    }


    /// Creates a new limit with both min and max set to zero.
    /// # Example
    /// ```rust
    /// use pid::Limit;
    /// let limit: Limit<f32> = Limit::zero();
    /// assert_eq!(limit.min, 0.0);
    /// assert_eq!(limit.max, 0.0);
    /// ```
    pub fn zero() -> Self {
        Self {
            min: T::zero(),
            max: T::zero(),
        }
    }

    /// Saturates the input `value` according to the `limit` (`limit.min <= output <= limit.max`).
    pub fn apply(&self, value: T) -> T {
        num_traits::clamp(value, self.min, self.max)
    }
}

// Implement Into<Limit> for all types that satisy Into<T> where T: Number.
// This avoids breaking the current API while allowing for more flexible limits.
impl<T: Number> From<T> for Limit<T> {
    fn from(value: T) -> Self {
        Limit::symmetric(value)
    }
}