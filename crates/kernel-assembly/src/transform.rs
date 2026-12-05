use kernel_geom::Axis3;
use kernel_math::DVec3;

/// Exact 3D rigid-body transformation in `SE(3)` represented by orthonormal rotation columns
/// `[col_x, col_y, col_z]` in `SO(3)` and a 3D `translation` vector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RigidTransform {
    /// Orthonormal columns of the 3x3 rotation matrix `R` (`R * v = v.x*rot[0] + v.y*rot[1] + v.z*rot[2]`).
    pub rot: [DVec3; 3],
    pub translation: DVec3,
}

impl Default for RigidTransform {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl RigidTransform {
    pub const IDENTITY: Self = Self {
        rot: [DVec3::X, DVec3::Y, DVec3::Z],
        translation: DVec3::ZERO,
    };

    #[inline]
    pub const fn from_translation(translation: DVec3) -> Self {
        Self {
            rot: [DVec3::X, DVec3::Y, DVec3::Z],
            translation,
        }
    }

    /// Constructs a rigid rotation around unit `axis` by `angle_rad` via Rodrigues' formula.
    pub fn from_axis_angle(axis: DVec3, angle_rad: f64) -> Self {
        let rot = rodrigues_matrix(axis, angle_rad);
        Self {
            rot,
            translation: DVec3::ZERO,
        }
    }

    /// Constructs a rigid transform directly from an `Axis3` orthonormal coordinate frame.
    #[inline]
    pub fn from_axis3(ax: Axis3) -> Self {
        let mut t = Self {
            rot: [ax.x_axis, ax.y_axis, ax.z_axis],
            translation: ax.origin,
        };
        t.orthonormalize();
        t
    }

    #[inline]
    pub fn to_axis3(&self) -> Axis3 {
        Axis3 {
            origin: self.translation,
            x_axis: self.rot[0],
            y_axis: self.rot[1],
            z_axis: self.rot[2],
        }
    }

    #[inline]
    pub fn transform_dir(&self, v: DVec3) -> DVec3 {
        self.rot[0] * v.x + self.rot[1] * v.y + self.rot[2] * v.z
    }

    #[inline]
    pub fn transform_point(&self, p: DVec3) -> DVec3 {
        self.translation + self.transform_dir(p)
    }

    /// Composes `self ∘ rhs`: applies `rhs` first, then `self`.
    pub fn compose(&self, rhs: &Self) -> Self {
        Self {
            rot: [
                self.transform_dir(rhs.rot[0]),
                self.transform_dir(rhs.rot[1]),
                self.transform_dir(rhs.rot[2]),
            ],
            translation: self.transform_point(rhs.translation),
        }
    }

    /// Exact inverse rigid transform `T^-1 = (R^T, -R^T t)`.
    pub fn inverse(&self) -> Self {
        let r0 = DVec3::new(self.rot[0].x, self.rot[1].x, self.rot[2].x);
        let r1 = DVec3::new(self.rot[0].y, self.rot[1].y, self.rot[2].y);
        let r2 = DVec3::new(self.rot[0].z, self.rot[1].z, self.rot[2].z);
        let inv_rot = [r0, r1, r2];
        let t = self.translation;
        let inv_t = -(r0 * t.x + r1 * t.y + r2 * t.z);
        Self {
            rot: inv_rot,
            translation: inv_t,
        }
    }

    /// Re-orthonormalizes the 3x3 rotation matrix onto `SO(3)` via Gram-Schmidt.
    pub fn orthonormalize(&mut self) {
        let x = if self.rot[0].length_squared() > 1e-18 {
            self.rot[0].normalize()
        } else {
            DVec3::X
        };
        let y_raw = self.rot[1] - x * self.rot[1].dot(x);
        let y = if y_raw.length_squared() > 1e-18 {
            y_raw.normalize()
        } else {
            let hint = if x.x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
            x.cross(hint).normalize()
        };
        let z = x.cross(y).normalize();
        self.rot = [x, y, z];
    }

    /// Left-multiplies an exact `se(3)` Lie-algebra twist `(omega, delta_t)` onto `self`:
    /// `R_new = exp([omega]×) * R`, `t_new = t + delta_t`.
    /// Preserves strict `SO(3)` orthogonality with zero gimbal lock!
    pub fn apply_twist(&self, omega: DVec3, delta_t: DVec3) -> Self {
        let angle = omega.length();
        let mut out = if angle > 1e-14 {
            let dr = rodrigues_matrix(omega / angle, angle);
            let mul = |v: DVec3| dr[0] * v.x + dr[1] * v.y + dr[2] * v.z;
            Self {
                rot: [mul(self.rot[0]), mul(self.rot[1]), mul(self.rot[2])],
                translation: self.translation + delta_t,
            }
        } else {
            Self {
                rot: self.rot,
                translation: self.translation + delta_t,
            }
        };
        out.orthonormalize();
        out
    }

    /// Frobenius + translation error metric between two `RigidTransform`s.
    pub fn approx_dist(&self, other: &Self) -> f64 {
        let t_err = (self.translation - other.translation).length();
        let r_err = (self.rot[0] - other.rot[0])
            .length()
            .max((self.rot[1] - other.rot[1]).length())
            .max((self.rot[2] - other.rot[2]).length());
        t_err.max(r_err)
    }
}

/// Exact Rodrigues SO(3) rotation matrix around `axis` by `angle_rad`.
fn rodrigues_matrix(axis: DVec3, angle_rad: f64) -> [DVec3; 3] {
    if axis.length_squared() < 1e-24 || angle_rad.abs() < 1e-15 {
        return [DVec3::X, DVec3::Y, DVec3::Z];
    }
    let k = axis.normalize();
    let (s, c) = angle_rad.sin_cos();
    let rot_v = |v: DVec3| v * c + k.cross(v) * s + k * (k.dot(v) * (1.0 - c));
    [rot_v(DVec3::X), rot_v(DVec3::Y), rot_v(DVec3::Z)]
}
