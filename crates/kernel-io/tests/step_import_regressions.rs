//! Regression tests for STEP constructs written by mainstream CAD exporters.
//! Each test checks an analytically known volume, area, or extent.

use std::f64::consts::PI;

use kernel_geom::{BasicSurface, Sphere, SurfaceMesh, tessellate_faces};
use kernel_io::{NurbsModelRef, StepNurbsImport, export_nurbs_model_step, import_step_nurbs};
use kernel_math::DVec3;

/// Minimal Part 21 writer: each call appends one entity and returns its id.
#[derive(Default)]
struct Step {
    body: String,
    next: usize,
}

impl Step {
    fn add(&mut self, text: &str) -> usize {
        self.next += 1;
        self.body.push_str(&format!("#{} = {text};\n", self.next));
        self.next
    }

    fn point(&mut self, p: [f64; 3]) -> usize {
        self.add(&format!(
            "CARTESIAN_POINT('',({:?},{:?},{:?}))",
            p[0], p[1], p[2]
        ))
    }

    fn dir(&mut self, d: [f64; 3]) -> usize {
        self.add(&format!("DIRECTION('',({:?},{:?},{:?}))", d[0], d[1], d[2]))
    }

    fn axis(&mut self, o: [f64; 3], z: [f64; 3], x: [f64; 3]) -> usize {
        let (o, z, x) = (self.point(o), self.dir(z), self.dir(x));
        self.add(&format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }

    fn vertex(&mut self, p: [f64; 3]) -> usize {
        let p = self.point(p);
        self.add(&format!("VERTEX_POINT('',#{p})"))
    }

    fn line(&mut self, o: [f64; 3], d: [f64; 3]) -> usize {
        let (o, d) = (self.point(o), self.dir(d));
        let v = self.add(&format!("VECTOR('',#{d},1.)"));
        self.add(&format!("LINE('',#{o},#{v})"))
    }

    fn circle(&mut self, o: [f64; 3], z: [f64; 3], x: [f64; 3], r: f64) -> usize {
        let a = self.axis(o, z, x);
        self.add(&format!("CIRCLE('',#{a},{r:?})"))
    }

    fn edge(&mut self, a: usize, b: usize, curve: usize) -> usize {
        self.add(&format!("EDGE_CURVE('',#{a},#{b},#{curve},.T.)"))
    }

    fn bound(&mut self, edges: &[(usize, bool)]) -> usize {
        let oes: Vec<String> = edges
            .iter()
            .map(|&(e, s)| {
                let s = if s { "T" } else { "F" };
                format!(
                    "#{}",
                    self.add(&format!("ORIENTED_EDGE('',*,*,#{e},.{s}.)"))
                )
            })
            .collect();
        let l = self.add(&format!("EDGE_LOOP('',({}))", oes.join(",")));
        self.add(&format!("FACE_BOUND('',#{l},.T.)"))
    }

    fn face(&mut self, bounds: &[usize], surf: usize) -> usize {
        let b: Vec<String> = bounds.iter().map(|b| format!("#{b}")).collect();
        self.add(&format!("ADVANCED_FACE('',({}),#{surf},.T.)", b.join(",")))
    }

    fn shell(&mut self, faces: &[usize]) -> usize {
        let f: Vec<String> = faces.iter().map(|f| format!("#{f}")).collect();
        self.add(&format!("CLOSED_SHELL('',({}))", f.join(",")))
    }

    fn solid(&mut self, faces: &[usize]) -> usize {
        let s = self.shell(faces);
        self.add(&format!("MANIFOLD_SOLID_BREP('',#{s})"))
    }

    /// Closed shell of an axis-aligned box with outward normals.
    fn box_shell(&mut self, lo: [f64; 3], hi: [f64; 3]) -> usize {
        let mut faces = Vec::new();
        for axis in 0..3 {
            for top in [false, true] {
                let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
                let mut corners = [[0.0; 3]; 4];
                for (k, &(s, t)) in [(0, 0), (1, 0), (1, 1), (0, 1)].iter().enumerate() {
                    corners[k][axis] = if top { hi[axis] } else { lo[axis] };
                    corners[k][b] = if s == 1 { hi[b] } else { lo[b] };
                    corners[k][c] = if t == 1 { hi[c] } else { lo[c] };
                }
                let mut n = [0.0; 3];
                n[axis] = if top { 1.0 } else { -1.0 };
                if !top {
                    corners.reverse();
                }
                let mut x = [0.0; 3];
                x[b] = 1.0;
                let ax = self.axis(corners[0], n, x);
                let plane = self.add(&format!("PLANE('',#{ax})"));
                let vs = corners.map(|p| self.vertex(p));
                let ln = self.line(corners[0], x);
                let es: Vec<(usize, bool)> = (0..4)
                    .map(|k| (self.edge(vs[k], vs[(k + 1) % 4], ln), true))
                    .collect();
                let bd = self.bound(&es);
                faces.push(self.face(&[bd], plane));
            }
        }
        self.shell(&faces)
    }

    fn import(&self) -> StepNurbsImport {
        let text = format!(
            "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n{}ENDSEC;\nEND-ISO-10303-21;\n",
            self.body
        );
        import_step_nurbs(&text).expect("synthetic STEP parses")
    }
}

const X: [f64; 3] = [1.0, 0.0, 0.0];
const Y: [f64; 3] = [0.0, 1.0, 0.0];
const Z: [f64; 3] = [0.0, 0.0, 1.0];
const O: [f64; 3] = [0.0; 3];

fn mesh(imp: &StepNurbsImport) -> SurfaceMesh {
    assert!(
        imp.warnings.is_empty() && imp.skipped_faces.is_empty(),
        "{:?}",
        imp.warnings
    );
    tessellate_faces(&imp.bodies.concat(), 48, 48)
}

fn volume(imp: &StepNurbsImport) -> f64 {
    let m = mesh(imp);
    let corners = m
        .triangles
        .iter()
        .map(|t| t.map(|i| m.positions[i as usize]));
    corners.map(|[a, b, c]| a.dot(b.cross(c)) / 6.0).sum()
}

fn area(imp: &StepNurbsImport) -> f64 {
    let m = mesh(imp);
    m.triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|i| m.positions[i as usize]);
            0.5 * (b - a).cross(c - a).length()
        })
        .sum()
}

fn bounds(imp: &StepNurbsImport) -> (DVec3, DVec3) {
    mesh(imp).positions.iter().fold(
        (DVec3::splat(f64::INFINITY), DVec3::splat(f64::NEG_INFINITY)),
        |(lo, hi), &p| (lo.min(p), hi.max(p)),
    )
}

#[track_caller]
fn assert_rel(got: f64, want: f64, tol: f64) {
    assert!(
        (got - want).abs() <= tol * want.abs(),
        "got {got:.5}, expected {want:.5}"
    );
}

/// SolidWorks/NX/CATIA place a part's SHAPE_REPRESENTATION and link the geometry to it
/// through a plain SHAPE_REPRESENTATION_RELATIONSHIP.
#[test]
fn assembly_placement_follows_plain_shape_representation_relationship() {
    for swapped in [false, true] {
        let mut s = Step::default();
        let sh = s.box_shell(O, [1.0, 1.0, 1.0]);
        let solid = s.add(&format!("MANIFOLD_SOLID_BREP('',#{sh})"));
        let from = s.axis(O, Z, X);
        let to = s.axis([10.0, 0.0, 0.0], Z, X);
        let absr = s.add(&format!(
            "ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),$)"
        ));
        let part = s.add(&format!("SHAPE_REPRESENTATION('',(#{from}),$)"));
        let top = s.add(&format!("SHAPE_REPRESENTATION('',(#{from},#{to}),$)"));
        let (a, b) = if swapped { (absr, part) } else { (part, absr) };
        s.add(&format!(
            "SHAPE_REPRESENTATION_RELATIONSHIP('','',#{a},#{b})"
        ));
        let idt = s.add(&format!("ITEM_DEFINED_TRANSFORMATION('','',#{from},#{to})"));
        s.add(&format!(
            "( REPRESENTATION_RELATIONSHIP('','',#{part},#{top}) \
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) \
             SHAPE_REPRESENTATION_RELATIONSHIP() )"
        ));
        let imp = s.import();
        assert_eq!(imp.bodies.len(), 1);
        let (lo, hi) = bounds(&imp);
        assert!(
            (lo.x - 10.0).abs() < 1e-9 && (hi.x - 11.0).abs() < 1e-9,
            "{lo:?} {hi:?}"
        );
    }
}

#[test]
fn oriented_void_shell_subtracts_from_volume() {
    let mut s = Step::default();
    let outer = s.box_shell(O, [4.0; 3]);
    let inner = s.box_shell([1.0; 3], [3.0; 3]);
    let void = s.add(&format!("ORIENTED_CLOSED_SHELL('',*,#{inner},.F.)"));
    s.add(&format!("BREP_WITH_VOIDS('',#{outer},(#{void}))"));
    let imp = s.import();
    assert_rel(volume(&imp), 56.0, 1e-9);
}

/// The extrusion VECTOR only gives a direction; the face bounds give the height.
#[test]
fn linear_extrusion_covers_face_bounds_beyond_unit_vector() {
    // Half-circle of radius 2 swept 10 units.
    let mut s = Step::default();
    let prof = s.circle(O, Z, X, 2.0);
    let d = s.dir(Z);
    let v = s.add(&format!("VECTOR('',#{d},1.)"));
    let surf = s.add(&format!("SURFACE_OF_LINEAR_EXTRUSION('',#{prof},#{v})"));
    let p = [
        [2.0, 0.0, -3.0],
        [-2.0, 0.0, -3.0],
        [-2.0, 0.0, 7.0],
        [2.0, 0.0, 7.0],
    ];
    let vs = p.map(|q| s.vertex(q));
    let (c0, c1) = (
        s.circle([0.0, 0.0, -3.0], Z, X, 2.0),
        s.circle([0.0, 0.0, 7.0], Z, X, 2.0),
    );
    let ln = s.line(p[0], Z);
    let es = [
        (s.edge(vs[0], vs[1], c0), true),
        (s.edge(vs[1], vs[2], ln), true),
        (s.edge(vs[3], vs[2], c1), false),
        (s.edge(vs[3], vs[0], ln), true),
    ];
    let b = s.bound(&es);
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    let imp = s.import();
    let (lo, hi) = bounds(&imp);
    assert!(
        (lo.z + 3.0).abs() < 1e-6 && (hi.z - 7.0).abs() < 1e-6,
        "{lo:?} {hi:?}"
    );
    assert_rel(area(&imp), PI * 2.0 * 10.0, 0.01);
}

/// An unbounded LINE profile sweeps a whole plane.
#[test]
fn linear_extrusion_of_line_is_unbounded() {
    let mut s = Step::default();
    let prof = s.line(O, X);
    let d = s.dir(Z);
    let v = s.add(&format!("VECTOR('',#{d},1.)"));
    let surf = s.add(&format!("SURFACE_OF_LINEAR_EXTRUSION('',#{prof},#{v})"));
    let p = [
        [-5.0, 0.0, -2.0],
        [5.0, 0.0, -2.0],
        [5.0, 0.0, 6.0],
        [-5.0, 0.0, 6.0],
    ];
    let vs = p.map(|q| s.vertex(q));
    let ln = s.line(O, X);
    let es: Vec<_> = (0..4)
        .map(|k| (s.edge(vs[k], vs[(k + 1) % 4], ln), true))
        .collect();
    let b = s.bound(&es);
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    assert_rel(area(&s.import()), 80.0, 1e-9);
}

/// Quarter cylinder (R=3, H=8) and quarter annulus described as surfaces of revolution of a LINE.
#[test]
fn revolution_of_line_covers_face_bounds() {
    for flat in [false, true] {
        let mut s = Step::default();
        let prof = s.line([3.0, 0.0, 0.0], if flat { X } else { Z });
        let (o, z) = (s.point(O), s.dir(Z));
        let ax = s.add(&format!("AXIS1_PLACEMENT('',#{o},#{z})"));
        let surf = s.add(&format!("SURFACE_OF_REVOLUTION('',#{prof},#{ax})"));
        let (r, h) = if flat { (7.0, 0.0) } else { (3.0, 8.0) };
        let p = [[3.0, 0.0, 0.0], [0.0, 3.0, 0.0], [0.0, r, h], [r, 0.0, h]];
        let vs = p.map(|q| s.vertex(q));
        let (c0, c1) = (s.circle(O, Z, X, 3.0), s.circle([0.0, 0.0, h], Z, X, r));
        let ln = s.line(O, Z);
        let es = [
            (s.edge(vs[0], vs[1], c0), true),
            (s.edge(vs[1], vs[2], ln), true),
            (s.edge(vs[3], vs[2], c1), false),
            (s.edge(vs[3], vs[0], ln), true),
        ];
        let b = s.bound(&es);
        let f = s.face(&[b], surf);
        s.solid(&[f]);
        let want = if flat {
            PI * (49.0 - 9.0) / 4.0
        } else {
            PI / 2.0 * 3.0 * 8.0
        };
        assert_rel(area(&s.import()), want, 0.01);
    }
}

fn sphere_surface(s: &mut Step, r: f64) -> usize {
    let a = s.axis(O, Z, X);
    s.add(&format!("SPHERICAL_SURFACE('',#{a},{r:?})"))
}

#[test]
fn full_sphere_with_vertex_loop_or_seam_imports() {
    let want = 4.0 / 3.0 * PI * 8.0;

    let mut s = Step::default();
    let surf = sphere_surface(&mut s, 2.0);
    let v = s.vertex([0.0, 0.0, 2.0]);
    let l = s.add(&format!("VERTEX_LOOP('',#{v})"));
    let b = s.add(&format!("FACE_BOUND('',#{l},.T.)"));
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    assert_rel(volume(&s.import()), want, 0.01);

    let mut s = Step::default();
    let surf = sphere_surface(&mut s, 2.0);
    let (sp, np) = (s.vertex([0.0, 0.0, -2.0]), s.vertex([0.0, 0.0, 2.0]));
    let seam = s.circle(O, [0.0, -1.0, 0.0], X, 2.0);
    let e = s.edge(sp, np, seam);
    let b = s.bound(&[(e, true), (e, false)]);
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    assert_rel(volume(&s.import()), want, 0.01);
}

/// Solid hemisphere, with the dome bounded by the equator alone or by equator + pole seam.
#[test]
fn hemisphere_dome_imports_for_both_poles() {
    for north in [true, false] {
        for seam in [false, true] {
            let sg = if north { 1.0 } else { -1.0 };
            let mut s = Step::default();
            let surf = sphere_surface(&mut s, 2.0);
            let eq = s.circle(O, Z, X, 2.0);
            let (v, pole) = (s.vertex([2.0, 0.0, 0.0]), s.vertex([0.0, 0.0, 2.0 * sg]));
            let e = s.edge(v, v, eq);
            let mut loop_e = vec![(e, north)];
            if seam {
                let c = s.circle(O, [0.0, -sg, 0.0], X, 2.0);
                let m = s.edge(v, pole, c);
                loop_e.extend([(m, true), (m, false)]);
            }
            let b = s.bound(&loop_e);
            let dome = s.face(&[b], surf);
            let ax = s.axis(O, [0.0, 0.0, -sg], X);
            let pl = s.add(&format!("PLANE('',#{ax})"));
            let b2 = s.bound(&[(e, !north)]);
            let base = s.face(&[b2], pl);
            s.solid(&[dome, base]);
            assert_rel(volume(&s.import()), 2.0 / 3.0 * PI * 8.0, 0.02);
        }
    }
}

/// One spherical octant touches the pole along two different meridians.
#[test]
fn spherical_octant_touching_pole_has_correct_area() {
    let mut s = Step::default();
    let surf = sphere_surface(&mut s, 2.0);
    let vs = [[2.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 2.0]].map(|p| s.vertex(p));
    let c = [
        s.circle(O, Z, X, 2.0),
        s.circle(O, X, Y, 2.0),
        s.circle(O, Y, Z, 2.0),
    ];
    let es: Vec<_> = (0..3)
        .map(|k| (s.edge(vs[k], vs[(k + 1) % 3], c[k]), true))
        .collect();
    let b = s.bound(&es);
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    assert_rel(area(&s.import()), 4.0 * PI * 4.0 / 8.0, 0.01);
}

/// Solid cone (R=3, H=4): lateral face bounded by its base circle, with or without an apex seam.
#[test]
fn cone_reaching_apex_imports() {
    for seam in [false, true] {
        let mut s = Step::default();
        let ax = s.axis(O, [0.0, 0.0, -1.0], X);
        let surf = s.add(&format!(
            "CONICAL_SURFACE('',#{ax},3.,{:?})",
            (3.0_f64 / 4.0).atan()
        ));
        let c = s.circle(O, Z, X, 3.0);
        let (v, apex) = (s.vertex([3.0, 0.0, 0.0]), s.vertex([0.0, 0.0, 4.0]));
        let e = s.edge(v, v, c);
        let mut es = vec![(e, true)];
        if seam {
            let ln = s.line([3.0, 0.0, 0.0], [-0.6, 0.0, 0.8]);
            let m = s.edge(v, apex, ln);
            es.extend([(m, true), (m, false)]);
        }
        let b = s.bound(&es);
        let side = s.face(&[b], surf);
        let pl = s.add(&format!("PLANE('',#{ax})"));
        let b2 = s.bound(&[(e, false)]);
        let base = s.face(&[b2], pl);
        s.solid(&[side, base]);
        assert_rel(volume(&s.import()), PI * 9.0 * 4.0 / 3.0, 0.02);
    }
}

/// Seam-less cylinder with a square window centred on the angle where the UV seam would fall.
#[test]
fn hole_straddling_seamless_cylinder_seam_is_cut_once() {
    for centre in [0.0_f64, 2.0] {
        let (r, h, half) = (5.0, 10.0, 0.8_f64);
        let mut s = Step::default();
        let ax = s.axis(O, Z, X);
        let surf = s.add(&format!("CYLINDRICAL_SURFACE('',#{ax},{r:?})"));
        let (c0, c1) = (s.circle(O, Z, X, r), s.circle([0.0, 0.0, h], Z, X, r));
        let (v0, v1) = (s.vertex([r, 0.0, 0.0]), s.vertex([r, 0.0, h]));
        let (e0, e1) = (s.edge(v0, v0, c0), s.edge(v1, v1, c1));
        let (b0, b1) = (s.bound(&[(e0, true)]), s.bound(&[(e1, false)]));
        let at = |a: f64, z: f64| [r * a.cos(), r * a.sin(), z];
        let (a, b) = (centre - half, centre + half);
        let w = [at(a, 4.0), at(a, 6.0), at(b, 6.0), at(b, 4.0)].map(|p| s.vertex(p));
        let (h0, h1) = (
            s.circle([0.0, 0.0, 4.0], Z, X, r),
            s.circle([0.0, 0.0, 6.0], Z, X, r),
        );
        let ln = s.line(O, Z);
        let es = [
            (s.edge(w[0], w[1], ln), true),
            (s.edge(w[1], w[2], h1), true),
            (s.edge(w[2], w[3], ln), true),
            (s.edge(w[0], w[3], h0), false),
        ];
        let b2 = s.bound(&es);
        let f = s.face(&[b0, b1, b2], surf);
        s.solid(&[f]);
        assert_rel(
            area(&s.import()),
            2.0 * PI * r * h - 2.0 * half * r * 2.0,
            0.01,
        );
    }
}

/// Seam-less fillet ring: quarter-torus band between two circles, crossing the tube's v = 0 angle.
#[test]
fn seamless_torus_band_imports() {
    let (big, r) = (5.0_f64, 1.0_f64);
    let mut s = Step::default();
    let ax = s.axis(O, Z, X);
    let surf = s.add(&format!("TOROIDAL_SURFACE('',#{ax},{big:?},{r:?})"));
    let q = std::f64::consts::FRAC_PI_4;
    let (rr, z) = (big + r * q.cos(), r * q.sin());
    let (c0, c1) = (
        s.circle([0.0, 0.0, -z], Z, X, rr),
        s.circle([0.0, 0.0, z], Z, X, rr),
    );
    let (v0, v1) = (s.vertex([rr, 0.0, -z]), s.vertex([rr, 0.0, z]));
    let (e0, e1) = (s.edge(v0, v0, c0), s.edge(v1, v1, c1));
    let (b0, b1) = (s.bound(&[(e0, true)]), s.bound(&[(e1, false)]));
    let f = s.face(&[b0, b1], surf);
    s.solid(&[f]);
    let want = 2.0 * PI * r * (big * 2.0 * q + r * 2.0 * q.sin());
    assert_rel(area(&s.import()), want, 0.01);
}

#[test]
fn exported_sphere_round_trips() {
    let sphere = BasicSurface::Sphere(Sphere::new(DVec3::new(1.0, 2.0, 3.0), 2.0).unwrap());
    let face = sphere.trimmed(&[], &[], true).unwrap();
    let model = NurbsModelRef {
        trimmed: &[&face],
        ..NurbsModelRef::default()
    };
    let imp = import_step_nurbs(&export_nurbs_model_step("s", &model)).unwrap();
    assert_rel(volume(&imp), 4.0 / 3.0 * PI * 8.0, 0.01);
}

/// A sphere face whose trim cannot be read must be reported, not replaced by the whole sphere.
#[test]
fn unreadable_bound_is_counted_as_dropped_face() {
    let mut s = Step::default();
    let surf = sphere_surface(&mut s, 2.0);
    let b = s.add("FACE_BOUND('',#9999,.T.)");
    let f = s.face(&[b], surf);
    s.solid(&[f]);
    let imp = s.import();
    assert_eq!((imp.bodies.len(), imp.warnings.len()), (0, 1));
}

#[test]
fn trimmed_faces_are_grouped_per_solid() {
    let mut s = Step::default();
    for x in [0.0, 5.0] {
        let sh = s.box_shell([x, 0.0, 0.0], [x + 1.0, 1.0, 1.0]);
        s.add(&format!("MANIFOLD_SOLID_BREP('',#{sh})"));
    }
    let imp = s.import();
    assert_eq!(imp.bodies.iter().map(Vec::len).collect::<Vec<_>>(), [6, 6]);
    assert!(imp.warnings.is_empty());
}
