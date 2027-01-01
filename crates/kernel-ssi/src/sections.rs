//! Cuts of surfaces with planes.

use kernel_geom::ParametricSurface;
use kernel_math::DVec3;

/// Result of slicing a set of NURBS/parametric surfaces with one section plane (Alias *Cross Sections*).
#[derive(Debug, Clone)]
pub struct CrossSectionResult {
    /// Index of the section plane in the input `planes` slice.
    pub plane_index: usize,
    /// Index of the sliced surface in the input `surfaces` slice.
    pub surface_index: usize,
    /// Fitted 3D `NurbsCurve` representing the exact planar section curve.
    pub curve: kernel_geom::NurbsCurve,
    /// Whether the section loop closed periodically.
    pub is_closed: bool,
    /// Maximum 3D SSI residual along this section curve.
    pub max_residual: f64,
}

/// Alias **Cross Sections**: slices `surfaces` with every plane in `planes` using certified SSI
/// (automatically expanding each plane's bounds to enclose each surface's bounding box) and returns
/// fitted 3D `NurbsCurve` section curves.
pub fn section_surfaces_with_planes<S: ParametricSurface>(
    surfaces: &[&S],
    planes: &[kernel_geom::Plane],
    config: crate::surfaces::intersect::SsiConfig,
) -> Vec<CrossSectionResult> {
    let mut out = Vec::new();
    for (p_idx, plane) in planes.iter().enumerate() {
        for (s_idx, &surf) in surfaces.iter().enumerate() {
            let bb = surf.bounding_box();
            // Project the 8 bounding-box corners onto the plane's local (u, v) axes
            let mn = bb.min();
            let mx = bb.max();
            let mut u_min = f64::INFINITY;
            let mut u_max = f64::NEG_INFINITY;
            let mut v_min = f64::INFINITY;
            let mut v_max = f64::NEG_INFINITY;
            for &x in &[mn.x, mx.x] {
                for &y in &[mn.y, mx.y] {
                    for &z in &[mn.z, mx.z] {
                        let d = DVec3::new(x, y, z) - plane.origin;
                        let u = d.dot(plane.x_axis);
                        let v = d.dot(plane.y_axis);
                        u_min = u_min.min(u);
                        u_max = u_max.max(u);
                        v_min = v_min.min(v);
                        v_max = v_max.max(v);
                    }
                }
            }
            let pad = 0.05 * bb.diagonal_len().max(1.0);
            let sized_plane =
                plane.with_bounds((u_min - pad, u_max + pad), (v_min - pad, v_max + pad));
            let ssi = crate::surfaces::intersect::intersect_surfaces(surf, &sized_plane, config);
            for branch in &ssi.curves {
                if let Ok(curve) = branch.to_nurbs_curve() {
                    out.push(CrossSectionResult {
                        plane_index: p_idx,
                        surface_index: s_idx,
                        curve,
                        is_closed: branch.is_closed,
                        max_residual: ssi.max_residual,
                    });
                }
            }
        }
    }
    out
}
