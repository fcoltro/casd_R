//! A whole product from nothing: the computer mouse of the sample scenes.

use super::*;
use crate::document::features::FeatureRecipe;

pub(super) fn named(doc: &StudioDoc, name: &str) -> u64 {
    let b = doc.bodies.iter().find(|b| b.name == name);
    b.unwrap_or_else(|| panic!("no {name}")).id
}

/// Every step works, and the top and the side run smoothly into the soft edge all round.
fn is_whole(doc: &StudioDoc) {
    for f in &doc.features {
        assert!(!f.status.is_error(), "{}: {:?}", f.op, f.status);
        assert!(!f.name.contains("WARNING"), "{}", f.name);
    }
    let edge = faces(doc, named(doc, "Soft Edge"));
    let edge = &edge[0].surface;
    let ((a, b), (c, d)) = (edge.domain_u(), edge.domain_v());
    let at = |u: f64, k: u32| edge.evaluate(u, c + (d - c) * f64::from(k) / 100.0);
    for name in ["Top", "Side"] {
        let host = faces(doc, named(doc, name));
        let near = NearestOn::new(&host[0].surface);
        // How far this end of the edge is from the surface, and from its direction.
        let off = |u: f64| {
            (0..=100).fold((0.0_f64, 0.0_f64), |most, k| {
                let e = at(u, k);
                let (q, p) = near.find(e.point);
                let n = host[0].surface.evaluate(q.x, q.y).normal().unwrap();
                let turn = n.cross(e.normal().unwrap()).length();
                (most.0.max((p - e.point).length()), most.1.max(turn))
            })
        };
        let (gap, turn) = [off(a), off(b)]
            .into_iter()
            .min_by(|x, y| x.0.total_cmp(&y.0))
            .unwrap();
        assert!(gap < 1e-4 && turn < 1e-3, "{name}: {gap:.1e} {turn:.1e}");
    }
    let middle = 0.5 * (a + b);
    let closes = (at(middle, 0).point - at(middle, 100).point).length();
    assert!(closes < 1e-9, "{closes:.1e}");
}

#[test]
fn a_mouse_from_nothing_can_be_changed_at_any_step() {
    let mut doc = StudioDoc::new();
    doc.load_preset("mouse").unwrap();
    is_whole(&doc);
    assert_eq!(doc.object_count(), 10);
    // Changed in the middle of its history, everything after it follows.
    let changes = [
        ("surface_fillet", r#""r_start":0.6"#, r#""r_start":0.4"#),
        ("extrude_curve", r#""draft_deg":4"#, r#""draft_deg":7"#),
    ];
    for (op, from, to) in changes {
        let f = doc.features.iter().find(|f| f.op == op).unwrap();
        let FeatureRecipe::Command(json) = &f.recipe else {
            panic!("{op}")
        };
        assert!(json.contains(from), "{json}");
        let (id, json) = (f.id, json.replace(from, to));
        doc.change_feature(id, &json, &Default::default()).unwrap();
        is_whole(&doc);
    }
}
