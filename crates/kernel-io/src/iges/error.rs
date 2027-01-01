//! What can go wrong with an IGES file.

use std::fmt;

/// Error returned while parsing an IGES 5.3 fixed-80-column ASCII exchange file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum IgesError {
    InvalidFormat(String),
    InvalidGeometry(String),
}

impl fmt::Display for IgesError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidFormat(m) => write!(f, "IGES format error: {m}"),
            Self::InvalidGeometry(m) => write!(f, "IGES geometry error: {m}"),
        }
    }
}

impl std::error::Error for IgesError {}
