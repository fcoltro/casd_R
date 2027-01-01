//! What an object is made of, and how it is moved.

use kernel_geom::{BezierCurve, BezierSurface, NurbsCurve, NurbsSurface, TrimmedNurbsSurface};
use kernel_math::{DVec3, DVec4};
use kernel_variational::{BoundaryRibbon, MultiSidedPatch};

/// What an object is made of.
#[derive(Debug, Clone)]
#[allow(clippy::large_enum_variant)]
pub enum BodyKind {
    Curve3D {
        curve: NurbsCurve,
        closed: bool,
    },
    /// One or more NURBS surfaces, whole or trimmed, that are one object.
    Surfaces {
        faces: Vec<TrimmedNurbsSurface>,
    },
    /// Single-span Class-A patches.
    BezierGroup {
        patches: Vec<BezierSurface>,
        continuity: String,
    },
    /// A patch with any number of sides.
    MultiSided {
        patch: MultiSidedPatch,
        continuity: String,
    },
    PolygonMesh {
        positions: Vec<DVec3>,
        normals: Vec<DVec3>,
        triangles: Vec<[u32; 3]>,
        source: String,
    },
}

/// How a kind of object is presented in the lists and the inspector.
#[derive(Debug, Clone, Copy)]
pub struct RepInfo {
    /// Short label.
    pub pill: &'static str,
    /// `curve`, `nurbs` or `polygon`.
    pub category: &'static str,
    pub title: &'static str,
    /// What one can do with it.
    pub ops: &'static str,
    pub rgb: [f32; 3],
}

/// An affine map: of points, of directions, and of the normals of a mesh.
struct Map<'a> {
    point: &'a dyn Fn(DVec3) -> DVec3,
    vector: &'a dyn Fn(DVec3) -> DVec3,
    normal: &'a dyn Fn(DVec3) -> DVec3,
    /// Whether it turns left into right.
    mirrors: bool,
}

pub(crate) fn rotated(v: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    let (s, c) = angle.sin_cos();
    v * c + axis.cross(v) * s + axis * (axis.dot(v) * (1.0 - c))
}

pub(crate) fn reflected(v: DVec3, n: DVec3) -> DVec3 {
    v - n * (2.0 * v.dot(n))
}

pub(crate) fn scaled(p: DVec3, pivot: DVec3, f: DVec3) -> DVec3 {
    let d = p - pivot;
    pivot + DVec3::new(d.x * f.x, d.y * f.y, d.z * f.z)
}

impl BodyKind {
    pub fn surface(surface: NurbsSurface) -> Self {
        Self::surfaces(vec![surface])
    }

    pub fn surfaces(surfaces: Vec<NurbsSurface>) -> Self {
        Self::Surfaces {
            faces: surfaces
                .into_iter()
                .map(TrimmedNurbsSurface::untrimmed)
                .collect(),
        }
    }

    /// The NURBS faces it has, none for curves and meshes.
    pub fn faces(&self) -> Vec<TrimmedNurbsSurface> {
        let whole = |p: &[BezierSurface]| {
            p.iter()
                .map(|p| TrimmedNurbsSurface::untrimmed(p.to_nurbs()))
                .collect()
        };
        match self {
            Self::Surfaces { faces } => faces.clone(),
            Self::BezierGroup { patches, .. } => whole(patches),
            Self::Curve3D { .. } | Self::MultiSided { .. } | Self::PolygonMesh { .. } => Vec::new(),
        }
    }

    pub fn rep_info(&self) -> RepInfo {
        match self {
            Self::Curve3D { closed, .. } => RepInfo {
                pill: if *closed { "CLOSED CURVE" } else { "CURVE" },
                category: "curve",
                title: if *closed {
                    "Closed NURBS curve"
                } else {
                    "NURBS curve"
                },
                ops: "Extrude, revolve, pipe, loft, sweep, offset, edit control points",
                rgb: [0.16, 0.86, 0.90],
            },
            Self::Surfaces { faces } => RepInfo {
                pill: if faces.len() == 1 {
                    "SURFACE"
                } else {
                    "JOINED"
                },
                category: "nurbs",
                title: if faces.len() == 1 {
                    "NURBS surface"
                } else {
                    "Joined NURBS surfaces"
                },
                ops: "Fillet, blend, thicken, join, edit control points",
                rgb: [0.65, 0.55, 0.98],
            },
            Self::BezierGroup { .. } => RepInfo {
                pill: "CLASS A",
                category: "nurbs",
                title: "Class-A surface",
                ops: "Match, fair, raise the degree, fillet, blend, thicken",
                rgb: [0.76, 0.52, 0.99],
            },
            Self::MultiSided { .. } => RepInfo {
                pill: "N-SIDED",
                category: "nurbs",
                title: "xNURBS patch with many sides",
                ops: "Change continuity, fullness and bulge",
                rgb: [0.85, 0.48, 0.98],
            },
            Self::PolygonMesh { .. } => RepInfo {
                pill: "MESH",
                category: "polygon",
                title: "Triangle mesh",
                ops: "Reduce, remesh, repair, export",
                rgb: [0.96, 0.48, 0.42],
            },
        }
    }

    /// Changes all control points, which changes the exact shape as they say.
    fn apply(&mut self, map: &Map) {
        let point = map.point;
        let hom = |h: &mut DVec4| {
            let p = point(h.truncate() / h.w) * h.w;
            *h = DVec4::new(p.x, p.y, p.z, h.w);
        };
        let patch = |b: &mut BezierSurface| {
            let (n, m) = (b.deg_u(), b.deg_v());
            let old = b.clone();
            for i in 0..=n {
                for j in 0..=m {
                    *b.cp_mut(i, j) = point(old.cp(if map.mirrors { n - i } else { i }, j));
                }
            }
        };
        match self {
            Self::Curve3D { curve, .. } => curve.control_points_hom_mut().iter_mut().for_each(hom),
            Self::Surfaces { faces } => {
                for f in faces {
                    f.surface.control_points_hom_mut().iter_mut().for_each(hom);
                    // The normal stays on the same side.
                    if map.mirrors {
                        *f = f.reversed();
                    }
                }
            }
            Self::BezierGroup { patches, .. } => patches.iter_mut().for_each(patch),
            Self::MultiSided { patch: p, .. } => {
                *p = transform_multisided_patch(p, map.point, map.vector)
            }
            Self::PolygonMesh {
                positions,
                normals,
                triangles,
                ..
            } => {
                positions.iter_mut().for_each(|p| *p = point(*p));
                for n in normals {
                    let to = (map.normal)(*n);
                    *n = if to.length_squared() > 0.0 {
                        to.normalize()
                    } else {
                        *n
                    };
                }
                if map.mirrors {
                    triangles.iter_mut().for_each(|t| t.swap(1, 2));
                }
            }
        }
    }

    pub(crate) fn translate(&mut self, by: DVec3) {
        self.apply(&Map {
            point: &|p| p + by,
            vector: &|v| v,
            normal: &|n| n,
            mirrors: false,
        });
    }

    pub(crate) fn rotate(&mut self, pivot: DVec3, axis: DVec3, angle: f64) {
        let turn = |v| rotated(v, axis, angle);
        self.apply(&Map {
            point: &|p| pivot + turn(p - pivot),
            vector: &turn,
            normal: &turn,
            mirrors: false,
        });
    }

    pub(crate) fn scale(&mut self, pivot: DVec3, f: DVec3) {
        self.apply(&Map {
            point: &|p| scaled(p, pivot, f),
            vector: &|v| scaled(v, DVec3::ZERO, f),
            normal: &|n| DVec3::new(n.x / f.x, n.y / f.y, n.z / f.z),
            mirrors: f.x * f.y * f.z < 0.0,
        });
    }

    pub(crate) fn mirror(&mut self, origin: DVec3, n: DVec3) {
        let flip = |v| reflected(v, n);
        self.apply(&Map {
            point: &|p| origin + flip(p - origin),
            vector: &flip,
            normal: &flip,
            mirrors: true,
        });
    }

    /// Moves a control point, counted through all surfaces.
    pub(crate) fn move_cv(&mut self, mut index: usize, by: DVec3) -> Result<(), String> {
        let shift = |h: &mut DVec4| *h += DVec4::new(by.x * h.w, by.y * h.w, by.z * h.w, 0.0);
        let none = Err(format!("There is no control point {index}"));
        match self {
            Self::Curve3D { curve, closed } => {
                let hom = curve.control_points_hom_mut();
                let last = hom.len() - 1;
                if index > last {
                    return none;
                }
                shift(&mut hom[index]);
                // The ends of a closed curve stay together.
                if *closed && (index == 0 || index == last) && last > 0 {
                    shift(&mut hom[last - index]);
                }
                Ok(())
            }
            Self::Surfaces { faces } => {
                for f in faces {
                    let hom = f.surface.control_points_hom_mut();
                    if let Some(h) = hom.get_mut(index) {
                        shift(h);
                        return Ok(());
                    }
                    index -= hom.len();
                }
                none
            }
            Self::BezierGroup { patches, .. } => {
                for p in patches {
                    let (nu, nv) = (p.deg_u() + 1, p.deg_v() + 1);
                    if index < nu * nv {
                        *p.cp_mut(index / nv, index % nv) += by;
                        return Ok(());
                    }
                    index -= nu * nv;
                }
                none
            }
            Self::MultiSided { patch, .. } if index == 0 => {
                patch.center_point += by;
                Ok(())
            }
            Self::MultiSided { .. } => none,
            Self::PolygonMesh { .. } => Err("A mesh has no control points".into()),
        }
    }
}

fn transform_multisided_patch(
    patch: &MultiSidedPatch,
    f_pt: impl Fn(DVec3) -> DVec3,
    f_vec: impl Fn(DVec3) -> DVec3,
) -> MultiSidedPatch {
    let new_ribbons: Vec<BoundaryRibbon> = patch
        .ribbons()
        .iter()
        .map(|r| {
            let pos_pts: Vec<DVec3> = r
                .position
                .control_points()
                .iter()
                .map(|&p| f_pt(p))
                .collect();
            let pos = BezierCurve::new(pos_pts).expect("transformed ribbon pos");
            let d1 = r.cross_d1.as_ref().map(|c| {
                let pts: Vec<DVec3> = c.control_points().iter().map(|&v| f_vec(v)).collect();
                BezierCurve::new(pts).expect("transformed d1")
            });
            let d2 = r.cross_d2.as_ref().map(|c| {
                let pts: Vec<DVec3> = c.control_points().iter().map(|&v| f_vec(v)).collect();
                BezierCurve::new(pts).expect("transformed d2")
            });
            BoundaryRibbon {
                position: pos,
                cross_d1: d1,
                cross_d2: d2,
                continuity: r.continuity,
            }
        })
        .collect();
    let mut out = MultiSidedPatch::new(new_ribbons, 1e-2).unwrap_or_else(|_| patch.clone());
    out.fullness = patch.fullness;
    out.center_point = f_pt(patch.center_point);
    out.interior_strength = patch.interior_strength;
    out
}
