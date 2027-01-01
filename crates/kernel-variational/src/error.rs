use std::fmt;

use kernel_math::MAX_BEZIER_DEGREE;

#[derive(Debug, Clone, PartialEq)]
pub enum VariationalError {
    InvalidDegree(usize),
    SolverFailed(&'static str),
}

impl fmt::Display for VariationalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDegree(d) => write!(
                f,
                "invalid variational degree {d} (must be in 2..={MAX_BEZIER_DEGREE})"
            ),
            Self::SolverFailed(msg) => write!(f, "variational solver failed: {msg}"),
        }
    }
}

impl std::error::Error for VariationalError {}
