//! What can go wrong with a STEP file.

use std::fmt;

/// Error returned while parsing or reconstructing an ISO 10303-21 STEP AP242 file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StepImportError {
    MissingDataSection,
    ParseError(String),
    InvalidGeometry(String),
}

impl fmt::Display for StepImportError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::MissingDataSection => write!(f, "STEP file missing DATA; ... ENDSEC; section"),
            Self::ParseError(msg) => write!(f, "STEP parse error: {msg}"),
            Self::InvalidGeometry(msg) => write!(f, "STEP geometry reconstruction error: {msg}"),
        }
    }
}

impl std::error::Error for StepImportError {}
