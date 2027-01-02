//! Fillets between two surfaces.

use kernel_class_a::Continuity;
use kernel_geom::{NurbsSurface, ParametricSurface, SurfaceEval};
use kernel_math::DVec3;

use crate::error::FilletError;
use crate::rail::fit::{Section, fit_blend, reject, valid_range};
use crate::rail::host::{Host, breaks_along};
use crate::rail::space::lift;
use crate::rail::takeoff::{Takeoff, polynomial_section};
use crate::rail::trim::Joint;
use crate::surfaces::options::{FilletSection, SurfaceFilletOptions, SurfaceFilletResult};
use crate::surfaces::roller::{Contact, Guide, Roller, Size};

fn check_form(form_factor: f64) -> Result<(), FilletError> {
    if (0.1..=2.0).contains(&form_factor) {
        Ok(())
    } else {
        Err(FilletError::InvalidParameter(
            "the form factor must be between 0.1 and 2.0",
        ))
    }
}

/// Builds a fillet between two NURBS surfaces. They do not have to touch: it is enough that a ball
/// of the given size can roll along both. The fillet runs as far as both surfaces reach.
///
/// # Errors
/// [`FilletError::DoesNotFit`] if no ball of that size touches both surfaces on the chosen sides.
pub fn surface_fillet(
    surface_a: &NurbsSurface,
    surface_b: &NurbsSurface,
    options: &SurfaceFilletOptions,
) -> Result<SurfaceFilletResult, FilletError> {
    options.size.validate()?;
    options.tolerances.validate()?;
    let continuity = match options.section {
        FilletSection::Linear => Continuity::G0,
        FilletSection::Circular | FilletSection::Chordal => Continuity::G1,
        FilletSection::Conic { form_factor } => {
            check_form(form_factor)?;
            Continuity::G1
        }
        FilletSection::Curvature {
            continuity,
            form_factor,
        } => {
            if continuity < Continuity::G2 {
                return Err(FilletError::InvalidParameter(
                    "a curvature section needs G2 or G3",
                ));
            }
            check_form(form_factor)?;
            continuity
        }
    };
    let sign = |flip: bool| if flip { -1.0 } else { 1.0 };
    let roller = Roller {
        a: Host::new(surface_a),
        b: Host::new(surface_b),
        side: [sign(options.flip_a), sign(options.flip_b)],
    };
    let typical = options.size.eval(0.5);
    let guide = if options.section == FilletSection::Chordal {
        // The radius that gives the chord depends on the angle between the surfaces, so find a
        // ball that rolls at all and then correct its size in the middle of its path.
        let first = [0.7, 1.0, 0.5, 2.0, 0.25]
            .into_iter()
            .find_map(|f| Guide::trace(&roller, f * typical, options.near).ok())
            .ok_or(FilletError::DoesNotFit)?;
        let middle = first.contact(&roller, &first.path(), 0.5, Size::Chord(typical));
        match middle {
            Some(c) => Guide::trace(&roller, c.radius, options.near).unwrap_or(first),
            None => first,
        }
    } else {
        Guide::trace(&roller, typical, options.near)?
    };
    if guide.closed && (options.size.eval(0.0) - options.size.eval(1.0)).abs() > 1e-12 * typical {
        return Err(FilletError::InvalidParameter(
            "on a closed rail the size must be the same at both ends",
        ));
    }

    let path = guide.path();
    let contact = |g: f64| {
        let x = options.size.eval(g);
        let size = match options.section {
            FilletSection::Chordal => Size::Chord(x),
            _ => Size::Radius(x),
        };
        guide.contact(&roller, &path, g, size)
    };
    let (g0, g1) = valid_range(&|g| contact(g).is_some()).ok_or(FilletError::DoesNotFit)?;
    let closed = guide.closed && g0 == 0.0 && g1 == 1.0;
    let density = guide.density(&path);
    let steps = density.as_ref().map(|d| d.steps((g0, g1)));
    let section = |v: f64| {
        let g = match &steps {
            Some(s) => s.param(v),
            None => g0 + v * (g1 - g0),
        };
        let c = contact(g).ok_or(FilletError::DoesNotFit)?;
        fillet_section(&roller, &c, options.section)
    };
    let touching = |v: f64| section(v).ok().map(|s| s.uv);
    let breaks = breaks_along(
        &touching,
        [&roller.a, &roller.b],
        options.tolerances.position,
    );
    let fit = fit_blend(
        &section,
        [&roller.a, &roller.b].map(|h| Joint {
            host: Some(*h),
            continuity,
        }),
        (closed, &breaks),
        guide.radius,
        &options.tolerances,
    )?;
    let [Some(rail_a), Some(rail_b)] = fit.rails else {
        return Err(FilletError::DegenerateCorner);
    };
    let [seam_a, seam_b] = fit.reports;
    Ok(SurfaceFilletResult {
        surface: fit.surface,
        rail_a,
        rail_b,
        seam_a,
        seam_b,
        is_closed: closed,
        max_section_deviation: fit.max_section_deviation,
        converged: fit.converged,
    })
}

fn takeoff(
    e: &SurfaceEval,
    normal: DVec3,
    apex: DVec3,
    speed: f64,
    continuity: Continuity,
) -> Takeoff<'_> {
    Takeoff {
        point: e.point,
        target: Some((e, normal)),
        dir: reject(apex - e.point, normal),
        speed,
        continuity,
        crown: 0.0,
    }
}

fn fillet_section(
    roller: &Roller,
    c: &Contact,
    kind: FilletSection,
) -> Result<Section, FilletError> {
    let ea = roller.a.evaluate(c.a.x, c.a.y);
    let eb = roller.b.evaluate(c.b.x, c.b.y);
    let (Some(na), Some(nb)) = (ea.normal(), eb.normal()) else {
        return Err(FilletError::DegenerateCorner);
    };
    let r = c.radius;
    let centre =
        0.5 * (ea.point + na * (roller.side[0] * r) + eb.point + nb * (roller.side[1] * r));
    let (ra, rb) = ((ea.point - centre) / r, (eb.point - centre) / r);
    let angle = ra.cross(rb).length().atan2(ra.dot(rb));
    // Near 0 the surfaces are tangent already, near 180° the arc's tangents do not meet.
    if !(1e-4..3.1).contains(&angle) {
        return Err(FilletError::DegenerateCorner);
    }
    let cos = (0.5 * angle).cos();
    let apex = centre + (ra + rb).normalize() * (r / cos);
    let rows = match kind {
        FilletSection::Linear => vec![lift(ea.point, 1.0), lift(eb.point, 1.0)],
        FilletSection::Conic { form_factor } => {
            // How far the top of the section reaches from the chord to the apex.
            let reach = 1.0 - (1.0 - cos / (1.0 + cos)).powf(form_factor);
            vec![
                lift(ea.point, 1.0),
                lift(apex, reach / (1.0 - reach)),
                lift(eb.point, 1.0),
            ]
        }
        FilletSection::Circular | FilletSection::Chordal => {
            vec![lift(ea.point, 1.0), lift(apex, cos), lift(eb.point, 1.0)]
        }
        FilletSection::Curvature {
            continuity,
            form_factor,
        } => {
            // On flat sides the last control point a side defines lies a fraction `reach` of the
            // way to the apex. An arc-length derivative gives `natural`; the form factor moves it
            // between the contact and the apex without ever passing the apex, where the section
            // would fold.
            let (k, n) = if continuity == Continuity::G3 {
                (3.0, 7.0)
            } else {
                (2.0, 5.0)
            };
            let to_apex = r * (0.5 * angle).tan();
            let natural = k / n * r * angle / to_apex;
            let reach = 1.0 - (1.0 - natural).powf(form_factor);
            let speed = reach * to_apex * n / k;
            let side = |e, normal| takeoff(e, normal, apex, speed, continuity);
            polynomial_section(&side(&ea, na), &side(&eb, nb))
        }
    };
    Ok(Section {
        rows,
        uv: [c.a, c.b],
    })
}
