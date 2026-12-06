use kernel_math::{DVec2, DVec3};

/// Standard engineering drawing orthographic/isometric view presets.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProjectionView {
    Front,
    Back,
    Top,
    Bottom,
    Right,
    Left,
    Isometric,
}

/// Orthonormal orthographic projection camera for 2D technical drawing generation.
/// `view_dir` points **toward the viewer** (so larger `p · view_dir` is closer to the camera).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrthoCamera {
    pub name: &'static str,
    pub right: DVec3,
    pub up: DVec3,
    pub view_dir: DVec3,
}

impl OrthoCamera {
    /// Constructs an arbitrary orthonormal orthographic camera viewing from direction `from_dir`
    /// (pointing toward the viewer) with nominal up hint `up_hint`.
    pub fn from_direction(name: &'static str, from_dir: DVec3, up_hint: DVec3) -> Self {
        let view_dir = if from_dir.length_squared() > 1e-18 {
            from_dir.normalize()
        } else {
            DVec3::Z
        };
        let hint = if up_hint.cross(view_dir).length_squared() > 1e-12 {
            up_hint.normalize()
        } else if view_dir.z.abs() < 0.9 {
            DVec3::Z
        } else {
            DVec3::Y
        };
        let right = hint.cross(view_dir).normalize();
        let up = view_dir.cross(right).normalize();
        Self {
            name,
            right,
            up,
            view_dir,
        }
    }

    pub fn preset(view: ProjectionView) -> Self {
        match view {
            ProjectionView::Front => Self::from_direction("FRONT", -DVec3::Y, DVec3::Z),
            ProjectionView::Back => Self::from_direction("BACK", DVec3::Y, DVec3::Z),
            ProjectionView::Top => Self::from_direction("TOP", DVec3::Z, DVec3::Y),
            ProjectionView::Bottom => Self::from_direction("BOTTOM", -DVec3::Z, -DVec3::Y),
            ProjectionView::Right => Self::from_direction("RIGHT", DVec3::X, DVec3::Z),
            ProjectionView::Left => Self::from_direction("LEFT", -DVec3::X, DVec3::Z),
            ProjectionView::Isometric => {
                Self::from_direction("ISOMETRIC", DVec3::new(1.0, -1.0, 0.85), DVec3::Z)
            }
        }
    }

    /// Projects a 3D world point into `(2D drawing coord, viewer depth)`.
    #[inline]
    pub fn project(&self, p: DVec3) -> (DVec2, f64) {
        (DVec2::new(p.dot(self.right), p.dot(self.up)), p.dot(self.view_dir))
    }
}
