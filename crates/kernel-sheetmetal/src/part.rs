use std::f64::consts::PI;

use kernel_brep::{BRep, BooleanOp, Face, FeatureId, ProvenanceOp, Solid, SolidId, SurfaceGeom, Vertex, boolean_op};
use kernel_geom::{Axis3, Plane};
use kernel_math::{DVec2, DVec3};

use crate::bend::{
    BendDirection, SheetMetalParams, bend_allowance, is_valid_bend_angle,
};
use crate::dxf::{BendLine2D, BendRelief2D, FlatPattern2D};

/// Strongly-typed handle to a flange panel in a `SheetMetalPart` tree.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct FlangeId(pub usize);

/// Which edge of a rectangular parent panel a child bend attaches to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlangeEdge {
    /// `+X` edge (or tip edge of any child flange).
    PosX,
    /// `-X` edge (available on the base tab).
    NegX,
    /// `+Y` edge (available on the base tab).
    PosY,
    /// `-Y` edge (available on the base tab).
    NegY,
}

/// Circular or rectangular punch hole placed in a flange's local 2D `(u, v)` panel coordinates.
#[derive(Debug, Clone)]
pub struct SheetCutout {
    pub flange: FlangeId,
    /// Closed CCW 2D polygon in the target flange's local `(u, v)` frame (`u` along flange length,
    /// `v` across flange width).
    pub polygon_uv: Vec<DVec2>,
}

/// Child bend + straight flange leg attached to a parent flange edge.
#[derive(Debug, Clone)]
pub struct EdgeFlangeSpec {
    pub name: String,
    pub parent: FlangeId,
    pub edge: FlangeEdge,
    /// Bend angle in radians `(0, π]` (`π/2` = 90° flange, `π` = 180° hem).
    pub angle_rad: f64,
    /// Inside bend radius `R_in` (> 0).
    pub inner_radius: f64,
    /// Straight flat leg length beyond the bend tangent line (`> 0`).
    pub flat_leg_length: f64,
    /// Span `[v_start, v_end]` along the parent edge (`None` = full edge width; partial span triggers bend reliefs!).
    pub span_along_edge: Option<(f64, f64)>,
    pub direction: BendDirection,
}

/// Complete parametric tree-structured Sheet Metal Part supporting base tabs, multi-edge flanges,
/// multi-generation return flanges, 180° hems, Z-jogs, automatic bend reliefs, inner cutouts,
/// watertight 3D bent `BRep` synthesis, and exact 2D K-factor flat-pattern unfolding!
#[derive(Debug, Clone)]
pub struct SheetMetalPart {
    pub name: String,
    pub params: SheetMetalParams,
    /// Base tab X width (`[0, base_width]`).
    pub base_width: f64,
    /// Base tab Y length (`[0, base_length]`).
    pub base_length: f64,
    pub flanges: Vec<EdgeFlangeSpec>,
    pub cutouts: Vec<SheetCutout>,
}

/// Local 3D frame and 2D flat-pattern frame computed for each flange panel.
#[derive(Debug, Clone, Copy)]
struct PanelPlacement {
    /// 3D frame whose origin is at `(u=0, v=0, z=0)` of the panel's bottom skin (`+x` = along panel length,
    /// `+y` = across panel width, `+z` = thickness upward to `t`).
    frame_3d: Axis3,
    /// 2D flat-pattern origin + unit basis `(u_dir, v_dir)` matching `(u, v)` panel coordinates.
    flat_origin: DVec2,
    flat_u: DVec2,
    flat_v: DVec2,
    /// Panel `(u_len, v_len)` dimensions.
    u_len: f64,
    v_len: f64,
}

impl SheetMetalPart {
    pub fn new(
        name: impl Into<String>,
        base_width: f64,
        base_length: f64,
        params: SheetMetalParams,
    ) -> Self {
        Self {
            name: name.into(),
            params,
            base_width,
            base_length,
            flanges: Vec::new(),
            cutouts: Vec::new(),
        }
    }

    /// Returns the `FlangeId` of the root base tab (`FlangeId(0)`).
    #[inline]
    pub const fn base_tab(&self) -> FlangeId {
        FlangeId(0)
    }

    /// Attaches a bent edge flange to `parent` along `edge`. Returns the new `FlangeId`.
    pub fn add_flange(&mut self, spec: EdgeFlangeSpec) -> Result<FlangeId, &'static str> {
        if !is_valid_bend_angle(spec.angle_rad) {
            return Err("bend angle must be in (0, pi]");
        }
        if spec.inner_radius <= 1e-6 || spec.flat_leg_length <= 1e-6 {
            return Err("inner_radius and flat_leg_length must be positive");
        }
        if spec.parent.0 > self.flanges.len() {
            return Err("invalid parent FlangeId");
        }
        let id = FlangeId(self.flanges.len() + 1);
        self.flanges.push(spec);
        Ok(id)
    }

    /// Convenience builder: attaches an open or teardrop **180° Hem** onto `parent`'s `edge`.
    pub fn add_hem(
        &mut self,
        name: impl Into<String>,
        parent: FlangeId,
        edge: FlangeEdge,
        hem_length: f64,
        gap_radius: f64,
        direction: BendDirection,
    ) -> Result<FlangeId, &'static str> {
        self.add_flange(EdgeFlangeSpec {
            name: name.into(),
            parent,
            edge,
            angle_rad: PI,
            inner_radius: gap_radius.max(0.25 * self.params.thickness),
            flat_leg_length: hem_length,
            span_along_edge: None,
            direction,
        })
    }

    /// Convenience builder: adds a 2-bend **Z-Jog** step (first bend `angle_rad` `dir`, web `step_web`,
    /// then opposing return bend `angle_rad` returning parallel to the parent tab!).
    #[allow(clippy::too_many_arguments)]
    pub fn add_jog(
        &mut self,
        name: impl Into<String>,
        parent: FlangeId,
        edge: FlangeEdge,
        angle_rad: f64,
        step_web: f64,
        return_leg: f64,
        direction: BendDirection,
    ) -> Result<(FlangeId, FlangeId), &'static str> {
        let base_name = name.into();
        let opp = match direction {
            BendDirection::Up => BendDirection::Down,
            BendDirection::Down => BendDirection::Up,
        };
        let f1 = self.add_flange(EdgeFlangeSpec {
            name: format!("{base_name}_riser"),
            parent,
            edge,
            angle_rad,
            inner_radius: self.params.default_bend_radius,
            flat_leg_length: step_web,
            span_along_edge: None,
            direction,
        })?;
        let f2 = self.add_flange(EdgeFlangeSpec {
            name: format!("{base_name}_return"),
            parent: f1,
            edge: FlangeEdge::PosX,
            angle_rad,
            inner_radius: self.params.default_bend_radius,
            flat_leg_length: return_leg,
            span_along_edge: None,
            direction: opp,
        })?;
        Ok((f1, f2))
    }

    /// Adds a circular punch hole of `radius` at local `(u, v)` on `flange`.
    pub fn add_circular_hole(&mut self, flange: FlangeId, center_uv: DVec2, radius: f64, segs: usize) {
        let n = segs.max(12);
        let poly: Vec<DVec2> = (0..n)
            .map(|i| {
                let a = std::f64::consts::TAU * (i as f64) / (n as f64);
                DVec2::new(center_uv.x + radius * a.cos(), center_uv.y + radius * a.sin())
            })
            .collect();
        self.cutouts.push(SheetCutout {
            flange,
            polygon_uv: poly,
        });
    }

    /// Adds a rectangular punch window (`width × height`) centered at `center_uv` on `flange`.
    pub fn add_rect_cutout(&mut self, flange: FlangeId, center_uv: DVec2, width: f64, height: f64) {
        let hw = (width * 0.5).max(0.2);
        let hh = (height * 0.5).max(0.2);
        let poly = vec![
            DVec2::new(center_uv.x - hw, center_uv.y - hh),
            DVec2::new(center_uv.x + hw, center_uv.y - hh),
            DVec2::new(center_uv.x + hw, center_uv.y + hh),
            DVec2::new(center_uv.x - hw, center_uv.y + hh),
        ];
        self.cutouts.push(SheetCutout {
            flange,
            polygon_uv: poly,
        });
    }

    /// Adds an obround (stadium) mounting slot of total `length` (along U) and `width` (along V)
    /// centered at `center_uv` on `flange`.
    pub fn add_obround_slot(
        &mut self,
        flange: FlangeId,
        center_uv: DVec2,
        length: f64,
        width: f64,
        arc_segs: usize,
    ) {
        let r = (width * 0.5).max(0.2);
        let half_flat = ((length - width) * 0.5).max(0.0);
        let n = arc_segs.max(6);
        let mut poly = Vec::with_capacity(2 * (n + 1));
        // Right semicircle (-π/2 .. +π/2)
        for i in 0..=n {
            let a = -std::f64::consts::FRAC_PI_2 + PI * (i as f64 / n as f64);
            poly.push(DVec2::new(
                center_uv.x + half_flat + r * a.cos(),
                center_uv.y + r * a.sin(),
            ));
        }
        // Left semicircle (+π/2 .. 3π/2)
        for i in 0..=n {
            let a = std::f64::consts::FRAC_PI_2 + PI * (i as f64 / n as f64);
            poly.push(DVec2::new(
                center_uv.x - half_flat + r * a.cos(),
                center_uv.y + r * a.sin(),
            ));
        }
        self.cutouts.push(SheetCutout {
            flange,
            polygon_uv: poly,
        });
    }

    /// Resolves the edge start frame `(frame_3d, flat_orig, flat_out, flat_along, edge_len)` on a parent panel.
    fn parent_edge_frame(p: &PanelPlacement, edge: FlangeEdge) -> (Axis3, DVec2, DVec2, DVec2, f64) {
        let f = p.frame_3d;
        match edge {
            FlangeEdge::PosX => (
                Axis3 {
                    origin: f.origin + f.x_axis * p.u_len,
                    x_axis: f.x_axis,
                    y_axis: f.y_axis,
                    z_axis: f.z_axis,
                },
                p.flat_origin + p.flat_u * p.u_len,
                p.flat_u,
                p.flat_v,
                p.v_len,
            ),
            FlangeEdge::NegX => (
                Axis3 {
                    origin: f.origin + f.y_axis * p.v_len,
                    x_axis: -f.x_axis,
                    y_axis: -f.y_axis,
                    z_axis: f.z_axis,
                },
                p.flat_origin + p.flat_v * p.v_len,
                -p.flat_u,
                -p.flat_v,
                p.v_len,
            ),
            FlangeEdge::PosY => (
                Axis3 {
                    origin: f.origin + f.x_axis * p.u_len + f.y_axis * p.v_len,
                    x_axis: f.y_axis,
                    y_axis: -f.x_axis,
                    z_axis: f.z_axis,
                },
                p.flat_origin + p.flat_u * p.u_len + p.flat_v * p.v_len,
                p.flat_v,
                -p.flat_u,
                p.u_len,
            ),
            FlangeEdge::NegY => (
                Axis3 {
                    origin: f.origin,
                    x_axis: -f.y_axis,
                    y_axis: f.x_axis,
                    z_axis: f.z_axis,
                },
                p.flat_origin,
                -p.flat_v,
                p.flat_u,
                p.u_len,
            ),
        }
    }

    /// Computes exact 3D and 2D flat placements for all panels in the flange tree.
    fn compute_placements(&self) -> Vec<PanelPlacement> {
        let t = self.params.thickness;
        let mut placements = Vec::with_capacity(1 + self.flanges.len());
        placements.push(PanelPlacement {
            frame_3d: Axis3::world(DVec3::ZERO),
            flat_origin: DVec2::ZERO,
            flat_u: DVec2::new(1.0, 0.0),
            flat_v: DVec2::new(0.0, 1.0),
            u_len: self.base_width,
            v_len: self.base_length,
        });

        for spec in &self.flanges {
            let parent = placements[spec.parent.0];
            let (ef_3d, flat_e0, flat_out, flat_along, edge_len) =
                Self::parent_edge_frame(&parent, spec.edge);
            let (v0, v1) = spec.span_along_edge.unwrap_or((0.0, edge_len));
            let v0 = v0.clamp(0.0, edge_len);
            let v1 = v1.clamp(v0 + 1e-4, edge_len);
            let span_w = v1 - v0;

            let theta = spec.angle_rad;
            let r_in = spec.inner_radius;
            let r_out = r_in + t;
            let (s, c) = theta.sin_cos();

            // Exact 3D frame at the end of the bend arc (start of the straight flat leg)
            let leg_start_3d = match spec.direction {
                BendDirection::Up => {
                    // Bottom skin sweeps radius R_out around C = (0, t + R_in)
                    let dx = r_out * s;
                    let dz = (t + r_in) - r_out * c;
                    let orig = ef_3d.origin + ef_3d.y_axis * v0 + ef_3d.x_axis * dx + ef_3d.z_axis * dz;
                    let new_x = ef_3d.x_axis * c + ef_3d.z_axis * s;
                    let new_z = -ef_3d.x_axis * s + ef_3d.z_axis * c;
                    Axis3 {
                        origin: orig,
                        x_axis: new_x.normalize(),
                        y_axis: ef_3d.y_axis,
                        z_axis: new_z.normalize(),
                    }
                }
                BendDirection::Down => {
                    // Bend curves downward toward -Z: inner skin (bottom, z=0) sweeps radius R_in around C = (0, -R_in)
                    let dx = r_in * s;
                    let dz = -r_in + r_in * c;
                    let orig = ef_3d.origin + ef_3d.y_axis * v0 + ef_3d.x_axis * dx + ef_3d.z_axis * dz;
                    let new_x = ef_3d.x_axis * c - ef_3d.z_axis * s;
                    let new_z = ef_3d.x_axis * s + ef_3d.z_axis * c;
                    Axis3 {
                        origin: orig,
                        x_axis: new_x.normalize(),
                        y_axis: ef_3d.y_axis,
                        z_axis: new_z.normalize(),
                    }
                }
            };

            // Exact 2D flat-pattern placement shifted outward by Bend Allowance BA = θ * (R_in + K * t)
            let ba = bend_allowance(theta, r_in, t, self.params.k_factor);
            let flat_orig = flat_e0 + flat_along * v0 + flat_out * ba;
            placements.push(PanelPlacement {
                frame_3d: leg_start_3d,
                flat_origin: flat_orig,
                flat_u: flat_out,
                flat_v: flat_along,
                u_len: spec.flat_leg_length,
                v_len: span_w,
            });
        }
        placements
    }

    /// Unfolds the entire 3D sheet-metal part into an exact K-factor 2D `FlatPattern2D`
    /// with bend lines, bend allowances, inner cutouts, and automatic partial-flange bend reliefs.
    pub fn unfold_flat_pattern(&self) -> FlatPattern2D {
        let t = self.params.thickness;
        let placements = self.compute_placements();
        let mut panels = Vec::with_capacity(1 + self.flanges.len() * 2);
        let mut bend_lines = Vec::with_capacity(self.flanges.len());
        let mut reliefs = Vec::new();
        let mut total_area = self.base_width * self.base_length;

        // Base tab 2D rectangle
        panels.push(vec![
            DVec2::ZERO,
            DVec2::new(self.base_width, 0.0),
            DVec2::new(self.base_width, self.base_length),
            DVec2::new(0.0, self.base_length),
        ]);

        let rect_ccw = |o: DVec2, u: DVec2, v: DVec2, lu: f64, lv: f64| -> Vec<DVec2> {
            let mut poly = vec![o, o + u * lu, o + u * lu + v * lv, o + v * lv];
            let area = 0.5
                * ((poly[1].x - poly[0].x) * (poly[2].y - poly[0].y)
                    - (poly[1].y - poly[0].y) * (poly[2].x - poly[0].x));
            if area < 0.0 {
                poly.reverse();
            }
            poly
        };

        for (fi, spec) in self.flanges.iter().enumerate() {
            let parent = placements[spec.parent.0];
            let child = placements[fi + 1];
            let (_, flat_e0, flat_out, flat_along, edge_len) =
                Self::parent_edge_frame(&parent, spec.edge);
            let (v0, v1) = spec.span_along_edge.unwrap_or((0.0, edge_len));
            let v0 = v0.clamp(0.0, edge_len);
            let v1 = v1.clamp(v0 + 1e-4, edge_len);
            let span_w = v1 - v0;

            let ba = bend_allowance(spec.angle_rad, spec.inner_radius, t, self.params.k_factor);

            // Bend zone strip + straight leg panel
            let bend_orig = flat_e0 + flat_along * v0;
            panels.push(rect_ccw(bend_orig, flat_out, flat_along, ba, span_w));
            panels.push(rect_ccw(
                child.flat_origin,
                child.flat_u,
                child.flat_v,
                child.u_len,
                child.v_len,
            ));
            total_area += (ba + child.u_len) * span_w;

            // Bend centerline at 0.5 * BA
            let bl_start = bend_orig + flat_out * (0.5 * ba);
            let bl_end = bl_start + flat_along * span_w;
            bend_lines.push(BendLine2D {
                start: bl_start,
                end: bl_end,
                angle_rad: spec.angle_rad,
                inner_radius: spec.inner_radius,
                bend_allowance: ba,
                direction: spec.direction,
                label: spec.name.clone(),
            });

            // Automatic bend-relief notches at interior endpoints of partial-width flanges
            let rw = self.params.relief_width;
            let rd = self.params.relief_depth;
            if v0 > 1e-4 {
                let c0 = flat_e0 + flat_along * (v0 - rw).max(0.0) - flat_out * rd;
                let c1 = flat_e0 + flat_along * v0;
                reliefs.push(BendRelief2D {
                    min: DVec2::new(c0.x.min(c1.x), c0.y.min(c1.y)),
                    max: DVec2::new(c0.x.max(c1.x), c0.y.max(c1.y)),
                });
                total_area -= rw.min(v0) * rd;
            }
            if v1 < edge_len - 1e-4 {
                let c0 = flat_e0 + flat_along * v1 - flat_out * rd;
                let c1 = flat_e0 + flat_along * (v1 + rw).min(edge_len);
                reliefs.push(BendRelief2D {
                    min: DVec2::new(c0.x.min(c1.x), c0.y.min(c1.y)),
                    max: DVec2::new(c0.x.max(c1.x), c0.y.max(c1.y)),
                });
                total_area -= rw.min(edge_len - v1) * rd;
            }
        }

        // Transform all punch cutouts into 2D flat coordinates
        let mut cutouts_2d = Vec::with_capacity(self.cutouts.len());
        for cut in &self.cutouts {
            let Some(pl) = placements.get(cut.flange.0) else {
                continue;
            };
            let pts: Vec<DVec2> = cut
                .polygon_uv
                .iter()
                .map(|&uv| pl.flat_origin + pl.flat_u * uv.x + pl.flat_v * uv.y)
                .collect();
            let mut area = 0.0;
            for i in 0..pts.len() {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                area += a.x * b.y - b.x * a.y;
            }
            total_area -= 0.5 * area.abs();
            cutouts_2d.push(pts);
        }

        // Compute flat blank bounding box
        let mut mn = DVec2::new(f64::INFINITY, f64::INFINITY);
        let mut mx = DVec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for poly in &panels {
            for &p in poly {
                mn = DVec2::new(mn.x.min(p.x), mn.y.min(p.y));
                mx = DVec2::new(mx.x.max(p.x), mx.y.max(p.y));
            }
        }

        FlatPattern2D {
            panel_polygons: panels,
            bounds_min: mn,
            bounds_max: mx,
            total_area: total_area.max(0.0),
            cutouts: cutouts_2d,
            reliefs,
            bend_lines,
        }
    }

    /// Synthesizes a genuine watertight, closed genus-0 manifold 3D folded `BRep` solid
    /// (with smooth-grouped cylindrical bend transitions of `bend_segments` facets, exact straight
    /// flange plates, and subtracted punch holes) ready for downstream Booleans, HLR, meshing, or STEP!
    pub fn build_folded_brep(
        &self,
        brep: &mut BRep,
        bend_segments: usize,
        feature: FeatureId,
    ) -> Result<SolidId, &'static str> {
        let t = self.params.thickness;
        if t <= 1e-6 || self.base_width <= 1e-6 || self.base_length <= 1e-6 {
            return Err("sheet metal dimensions must be positive");
        }
        let placements = self.compute_placements();
        let n_seg = bend_segments.max(6);

        // Start with the base tab box [0, W] x [0, L] x [0, t]
        let mut solid = brep.create_box(
            DVec3::ZERO,
            DVec3::new(self.base_width, self.base_length, t),
            feature,
        );

        // Build each curved bend + straight flange leg as a watertight extruded 2D cross-section prism
        // in the bend's local XZ frame (extruded along Y in [v0, v1]) and fuse via exact BRep Union!
        for (fi, spec) in self.flanges.iter().enumerate() {
            let parent = placements[spec.parent.0];
            let (ef_3d, _, _, _, edge_len) = Self::parent_edge_frame(&parent, spec.edge);
            let (v0, v1) = spec.span_along_edge.unwrap_or((0.0, edge_len));
            let v0 = v0.clamp(0.0, edge_len);
            let v1 = v1.clamp(v0 + 1e-4, edge_len);

            let theta = spec.angle_rad;
            let r_in = spec.inner_radius;
            let r_out = r_in + t;
            let leg = spec.flat_leg_length;

            // Build CCW cross-section in local (x, z) plane:
            // Starts at parent seam (x=0, z=0) -> sweeps outer arc + straight outer leg -> tip -> inner leg + inner arc -> (0, t)
            let mut profile_xz: Vec<DVec2> = Vec::with_capacity(2 * n_seg + 4);
            match spec.direction {
                BendDirection::Up => {
                    // Outer arc (bottom skin, radius R_out around (0, t + R_in)) from phi = 0..theta
                    for k in 0..=n_seg {
                        let phi = theta * (k as f64) / (n_seg as f64);
                        let (sp, cp) = phi.sin_cos();
                        profile_xz.push(DVec2::new(r_out * sp, (t + r_in) - r_out * cp));
                    }
                    let (st, ct) = theta.sin_cos();
                    let tang = DVec2::new(ct, st);
                    let outer_tip = *profile_xz.last().unwrap() + tang * leg;
                    let inner_end = DVec2::new(r_in * st, (t + r_in) - r_in * ct);
                    let inner_tip = inner_end + tang * leg;
                    profile_xz.push(outer_tip);
                    profile_xz.push(inner_tip);
                    // Inner arc backwards from phi = theta..0
                    for k in (0..=n_seg).rev() {
                        let phi = theta * (k as f64) / (n_seg as f64);
                        let (sp, cp) = phi.sin_cos();
                        profile_xz.push(DVec2::new(r_in * sp, (t + r_in) - r_in * cp));
                    }
                }
                BendDirection::Down => {
                    // Outer (top) skin sweeps radius R_out around (0, -R_in); inner (bottom) sweeps R_in around (0, -R_in)
                    // Order CCW in (x, z): bottom inner arc 0..theta -> inner tip -> outer tip -> top outer arc theta..0
                    for k in 0..=n_seg {
                        let phi = theta * (k as f64) / (n_seg as f64);
                        let (sp, cp) = phi.sin_cos();
                        profile_xz.push(DVec2::new(r_in * sp, -r_in + r_in * cp));
                    }
                    let (st, ct) = theta.sin_cos();
                    let tang = DVec2::new(ct, -st);
                    let inner_tip = *profile_xz.last().unwrap() + tang * leg;
                    let outer_end = DVec2::new(r_out * st, -r_in + r_out * ct);
                    let outer_tip = outer_end + tang * leg;
                    profile_xz.push(inner_tip);
                    profile_xz.push(outer_tip);
                    for k in (0..=n_seg).rev() {
                        let phi = theta * (k as f64) / (n_seg as f64);
                        let (sp, cp) = phi.sin_cos();
                        profile_xz.push(DVec2::new(r_out * sp, -r_in + r_out * cp));
                    }
                }
            }

            let sg = brep.alloc_surface_group();
            let flange_solid = extrude_xz_prism_along_y(
                brep,
                ef_3d,
                &profile_xz,
                v0,
                v1,
                sg,
                FeatureId(feature.0 + 100 + fi as u64),
            )?;
            solid = boolean_op(
                brep,
                solid,
                flange_solid,
                BooleanOp::Union,
                FeatureId(feature.0 + 1000 + fi as u64),
            )
            .ok_or("failed to fuse sheet metal flange onto parent solid")?;
        }

        // Subtract any inner punch holes through their owning panel's thickness
        for (ci, cut) in self.cutouts.iter().enumerate() {
            let Some(pl) = placements.get(cut.flange.0) else {
                continue;
            };
            let hole_solid = extrude_uv_prism_along_z(
                brep,
                pl.frame_3d,
                &cut.polygon_uv,
                -0.25 * t,
                1.25 * t,
                FeatureId(feature.0 + 5000 + ci as u64),
            )?;
            solid = boolean_op(
                brep,
                solid,
                hole_solid,
                BooleanOp::Difference,
                FeatureId(feature.0 + 6000 + ci as u64),
            )
            .ok_or("failed to punch hole in sheet metal panel")?;
        }

        Ok(solid)
    }
}

/// Extrudes a CCW 2D polygon in a frame's `(x, z)` plane along `frame.y_axis` from `y0` to `y1`.
fn extrude_xz_prism_along_y(
    brep: &mut BRep,
    frame: Axis3,
    poly_xz: &[DVec2],
    y0: f64,
    y1: f64,
    surface_group: u64,
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    let m = poly_xz.len();
    if m < 3 || y1 <= y0 + 1e-8 {
        return Err("degenerate bend prism");
    }
    let to_3d = |xz: DVec2, y: f64| -> DVec3 {
        frame.origin + frame.x_axis * xz.x + frame.y_axis * y + frame.z_axis * xz.y
    };
    let v_front: Vec<_> = poly_xz
        .iter()
        .map(|&xz| brep.vertices.insert(Vertex { point: to_3d(xz, y0) }))
        .collect();
    let v_back: Vec<_> = poly_xz
        .iter()
        .map(|&xz| brep.vertices.insert(Vertex { point: to_3d(xz, y1) }))
        .collect();

    let mut faces = Vec::with_capacity(m + 2);
    let make_face = |brep: &mut BRep, verts: Vec<_>, normal: DVec3, sg: u64, label: &'static str| {
        let pts: Vec<DVec3> = verts
            .iter()
            .map(|&vid| brep.vertices.get(vid).unwrap().point)
            .collect();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let pl = Plane::from_origin_normal(cen, normal).unwrap_or(Plane {
            origin: cen,
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        });
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            cen,
            normal,
        );
        let fid = brep.faces.insert(Face {
            vertices: verts,
            normal,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: sg,
        });
        brep.provenance.bind_face(tag, fid);
        fid
    };

    // Note: in right-handed (x, y, z), (x × z) = -y! So CCW in (x, z) has outward normal -frame.y_axis!
    faces.push(make_face(brep, v_front.clone(), -frame.y_axis, 0, "flange_side_neg_y"));
    let mut back_verts = v_back.clone();
    back_verts.reverse();
    faces.push(make_face(brep, back_verts, frame.y_axis, 0, "flange_side_pos_y"));

    // Side quads connecting front[i]->front[j] reversed as [front[j], front[i], back[i], back[j]]
    for i in 0..m {
        let j = (i + 1) % m;
        let qv = vec![v_front[j], v_front[i], v_back[i], v_back[j]];
        let p0 = brep.vertices.get(qv[0]).unwrap().point;
        let p1 = brep.vertices.get(qv[1]).unwrap().point;
        let p3 = brep.vertices.get(qv[3]).unwrap().point;
        let n = (p1 - p0).cross(p3 - p0).normalize();
        faces.push(make_face(brep, qv, n, surface_group, "flange_skin"));
    }

    let sid = brep.solids.insert(Solid { faces });
    Ok(sid)
}

/// Extrudes a CCW 2D polygon in a frame's `(x, y)` plane along `frame.z_axis` from `z0` to `z1`.
fn extrude_uv_prism_along_z(
    brep: &mut BRep,
    frame: Axis3,
    poly_uv: &[DVec2],
    z0: f64,
    z1: f64,
    feature: FeatureId,
) -> Result<SolidId, &'static str> {
    let m = poly_uv.len();
    if m < 3 || z1 <= z0 + 1e-8 {
        return Err("degenerate cutout prism");
    }
    let to_3d = |uv: DVec2, z: f64| -> DVec3 {
        frame.origin + frame.x_axis * uv.x + frame.y_axis * uv.y + frame.z_axis * z
    };
    let v_bot: Vec<_> = poly_uv
        .iter()
        .map(|&uv| brep.vertices.insert(Vertex { point: to_3d(uv, z0) }))
        .collect();
    let v_top: Vec<_> = poly_uv
        .iter()
        .map(|&uv| brep.vertices.insert(Vertex { point: to_3d(uv, z1) }))
        .collect();

    let mut faces = Vec::with_capacity(m + 2);
    let make_face = |brep: &mut BRep, verts: Vec<_>, normal: DVec3, label: &'static str| {
        let pts: Vec<DVec3> = verts
            .iter()
            .map(|&vid| brep.vertices.get(vid).unwrap().point)
            .collect();
        let cen = pts.iter().copied().fold(DVec3::ZERO, |a, b| a + b) / (pts.len() as f64);
        let pl = Plane::from_origin_normal(cen, normal).unwrap_or(Plane {
            origin: cen,
            x_axis: DVec3::X,
            y_axis: DVec3::Y,
            u_range: (-1.0, 1.0),
            v_range: (-1.0, 1.0),
        });
        let tag = brep.provenance.record(
            feature,
            ProvenanceOp::Created,
            Vec::new(),
            None,
            label,
            cen,
            normal,
        );
        let fid = brep.faces.insert(Face {
            vertices: verts,
            normal,
            surface: SurfaceGeom::Plane(pl),
            tag,
            surface_group: 0,
        });
        brep.provenance.bind_face(tag, fid);
        fid
    };

    faces.push(make_face(brep, v_top.clone(), frame.z_axis, "cutout_top"));
    let mut bot_rev = v_bot.clone();
    bot_rev.reverse();
    faces.push(make_face(brep, bot_rev, -frame.z_axis, "cutout_bot"));

    for i in 0..m {
        let j = (i + 1) % m;
        let qv = vec![v_bot[i], v_bot[j], v_top[j], v_top[i]];
        let p0 = brep.vertices.get(qv[0]).unwrap().point;
        let p1 = brep.vertices.get(qv[1]).unwrap().point;
        let p3 = brep.vertices.get(qv[3]).unwrap().point;
        let n = (p1 - p0).cross(p3 - p0).normalize();
        faces.push(make_face(brep, qv, n, "cutout_wall"));
    }

    Ok(brep.solids.insert(Solid { faces }))
}
