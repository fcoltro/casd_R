use std::fmt;

#[derive(Debug, Clone, PartialEq)]
pub enum FilletError {
    InvalidRadius,
    DegenerateCorner,
    InvalidParameter(&'static str),
    /// No ball of the requested size touches both surfaces on the chosen sides.
    DoesNotFit,
    /// A rail ends inside the surface, so it does not cut it in two.
    RailDoesNotDivideSurface,
    /// The seam of a closed surface cuts the kept part in several pieces.
    TrimSplitBySeam,
    Fill(kernel_variational::FillError),
    Geom(kernel_geom::GeomError),
}

impl From<kernel_geom::GeomError> for FilletError {
    fn from(e: kernel_geom::GeomError) -> Self {
        Self::Geom(e)
    }
}

impl From<kernel_variational::FillError> for FilletError {
    fn from(e: kernel_variational::FillError) -> Self {
        Self::Fill(e)
    }
}

impl fmt::Display for FilletError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidRadius => write!(f, "fillet radius must be strictly positive"),
            Self::DegenerateCorner => write!(f, "degenerate or parallel planes cannot be filleted"),
            Self::InvalidParameter(msg) => write!(f, "invalid fillet parameter: {msg}"),
            Self::DoesNotFit => write!(f, "the blend does not fit between the surfaces"),
            Self::RailDoesNotDivideSurface => write!(f, "the rail does not divide the surface"),
            Self::TrimSplitBySeam => write!(f, "the surface's seam divides the trimmed part"),
            Self::Fill(e) => write!(f, "corner fill failed: {e}"),
            Self::Geom(e) => write!(f, "geometry error: {e}"),
        }
    }
}

impl std::error::Error for FilletError {}
