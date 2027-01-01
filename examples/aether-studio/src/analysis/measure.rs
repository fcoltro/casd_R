//! Lengths, angles and distances of what is selected.

use kernel_math::DVec3;
use kernel_mesh::compute_mass_properties;

use crate::document::state::StudioDoc;
use crate::objects::kind::BodyKind;

/// Exact geometric & mass properties measurement report for Inspector / Measure tool.
#[derive(Debug, Clone, Default)]
pub struct MeasureReport {
    pub volume: Option<f64>,
    pub surface_area: Option<f64>,
    pub centroid: Option<DVec3>,
    pub dims: Option<DVec3>,
    pub curve_length: Option<f64>,
    pub curve_closed: Option<bool>,
    pub edge_length: Option<f64>,
    pub pair_distance: Option<f64>,
    pub pair_min_clearance: Option<f64>,
}

impl StudioDoc {
    /// Computes exact geometric mass properties & distances for the current selection.
    pub fn measure_selection(
        &self,
        selected_ids: &[u64],
        picked_edge: Option<(u64, usize)>,
    ) -> MeasureReport {
        let mut rep = MeasureReport::default();
        if let Some((bid, ei)) = picked_edge
            && let Some(body) = self.bodies.iter().find(|b| b.id == bid)
            && let Some(em) = body.cache.edges_meta.iter().find(|e| e.edge_index == ei)
        {
            rep.edge_length = Some(em.length);
        }
        if selected_ids.len() >= 2
            && let (Some(a), Some(b)) = (
                self.bodies.iter().find(|x| x.id == selected_ids[0]),
                self.bodies.iter().find(|x| x.id == selected_ids[1]),
            )
        {
            let ca = (a.cache.aabb_min + a.cache.aabb_max) * 0.5;
            let cb = (b.cache.aabb_min + b.cache.aabb_max) * 0.5;
            rep.pair_distance = Some((cb - ca).length());
            // Exact AABB minimum separation distance (0 if overlapping)
            let dx = (a.cache.aabb_min.x - b.cache.aabb_max.x)
                .max(b.cache.aabb_min.x - a.cache.aabb_max.x)
                .max(0.0);
            let dy = (a.cache.aabb_min.y - b.cache.aabb_max.y)
                .max(b.cache.aabb_min.y - a.cache.aabb_max.y)
                .max(0.0);
            let dz = (a.cache.aabb_min.z - b.cache.aabb_max.z)
                .max(b.cache.aabb_min.z - a.cache.aabb_max.z)
                .max(0.0);
            rep.pair_min_clearance = Some((dx * dx + dy * dy + dz * dz).sqrt());
        }
        let Some(first_id) = selected_ids.first().copied() else {
            return rep;
        };
        let Some(body) = self.bodies.iter().find(|b| b.id == first_id) else {
            return rep;
        };
        let dims = body.cache.aabb_max - body.cache.aabb_min;
        if dims.x.is_finite() && dims.y.is_finite() && dims.z.is_finite() {
            rep.dims = Some(dims);
        }
        if let BodyKind::Curve3D { curve, closed } = &body.kind {
            rep.curve_length = Some(curve.arc_length(32));
            rep.curve_closed = Some(*closed);
        } else if !body.cache.triangles.is_empty() {
            let m = compute_mass_properties(&body.cache.positions, &body.cache.triangles, 1.0);
            rep.surface_area = Some(m.surface_area);
            if body.cache.closed {
                rep.volume = Some(m.volume.abs());
                rep.centroid = Some(m.centroid);
            }
        }
        rep
    }
}
