//! Long random sessions: whatever is done, undo and redo bring back the same states, a project
//! file holds all of it, and running the history again makes the same shapes.

use kernel_math::DVec3;

use crate::app::options::CreateTool;
use crate::app::state::StudioApp;
use crate::document::json::json_str;
use crate::document::state::StudioDoc;
use crate::io::project::{encode_project, fingerprint};

struct Dice(u64);

impl Dice {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn below(&mut self, n: usize) -> usize {
        ((self.next() * n as f64) as usize).min(n.saturating_sub(1))
    }

    /// Between -2 and 2, in steps of a quarter.
    fn length(&mut self) -> f64 {
        (self.next() * 16.0).round() / 4.0 - 2.0
    }
}

fn state(app: &StudioApp) -> u64 {
    fingerprint(&app.doc, &app.named_views, &app.eng)
}

/// How the two documents differ in shape, if they do.
fn difference(a: &StudioDoc, b: &StudioDoc) -> Option<String> {
    let ids = |d: &StudioDoc| {
        let mut ids: Vec<u64> = d.bodies.iter().map(|b| b.id).collect();
        ids.sort_unstable();
        ids
    };
    if ids(a) != ids(b) {
        return Some(format!("objects {:?} became {:?}", ids(a), ids(b)));
    }
    a.bodies.iter().find_map(|x| {
        let y = b.bodies.iter().find(|y| y.id == x.id)?;
        let (p, q) = (&x.cache.positions, &y.cache.positions);
        let (c, d) = (&x.cache.cv_points, &y.cache.cv_points);
        let far = |p: &[DVec3], q: &[DVec3]| {
            p.len() != q.len() || p.iter().zip(q).any(|(a, b)| (*a - *b).length() > 1e-5)
        };
        (far(p, q) || far(c, d)).then(|| format!("{} #{} has another shape", x.name, x.id))
    })
}

/// Linked steps between objects that do touch, which random picks seldom make.
fn with_links(app: &mut StudioApp, round: usize) {
    let id = |app: &StudioApp, name: &str| {
        let found = app.doc.bodies.iter().find(|b| b.name == name);
        found.unwrap_or_else(|| panic!("no {name}")).id
    };
    let [wall, floor] = ["Corner Wall 1", "Corner Floor"].map(|n| id(app, n));
    let [panel, curve] = ["Panel A", "Curve on Panel A"].map(|n| id(app, n));
    let fillet = format!(
        r#"{{"op":"surface_fillet","ids":[{wall},{floor}],"section":"g2","r_start":0.3,"live":true}}"#
    );
    let lines = format!(r#"{{"op":"surface_curves","ids":[{panel},{curve}],"live":true}}"#);
    let trim = format!(
        r#"{{"op":"trim_surface","id":{panel},"face":1,"by":[{curve}],"uv":[0.2,0.2],"live":true}}"#
    );
    let steps = [
        vec![],
        vec![fillet.clone()],
        vec![lines],
        vec![trim, fillet],
        vec![],
    ];
    for json in &steps[round % 5] {
        assert!(app.exec_cmd(json, false), "{json}: {}", app.toast);
    }
    if round % 5 == 4 {
        // A loft between two edges that follows both of its surfaces.
        let other = id(app, "Panel B");
        let mut curves = Vec::new();
        for body in [panel, other] {
            let json = format!(
                r#"{{"op":"extract_edge_curve","id":{body},"edges":[1],"at":[0,1,0.5],"live":true}}"#
            );
            assert!(app.exec_cmd(&json, false), "{json}: {}", app.toast);
            curves.push(app.doc.bodies.last().unwrap().id);
        }
        let json = format!(
            r#"{{"op":"loft","start":"G1","end":"G2","ids":{curves:?},"live":true,"on":[{panel},{other}]}}"#
        );
        assert!(app.exec_cmd(&json, false), "{json}: {}", app.toast);
    }
}

/// One thing somebody does, as a command.
fn something(app: &mut StudioApp, dice: &mut Dice) -> Option<String> {
    let ids: Vec<u64> = (app.doc.bodies.iter())
        .filter(|b| b.in_scene())
        .map(|b| b.id)
        .collect();
    let id = *ids.get(dice.below(ids.len()))?;
    let other = ids[dice.below(ids.len())];
    let (x, y, z) = (dice.length(), dice.length(), dice.length());
    Some(match dice.below(24) {
        0 | 1 => format!(r#"{{"op":"translate","id":{id},"dx":{x},"dy":{y},"dz":{z}}}"#),
        2 => format!(
            r#"{{"op":"rotate","ids":[{id},{other}],"axis":"z","angle":{}}}"#,
            x * 40.0
        ),
        3 => format!(r#"{{"op":"scale","id":{id},"s":{}}}"#, 1.0 + x / 4.0),
        4 | 5 => {
            let n = (app.doc.bodies.iter().find(|b| b.id == id))?
                .cache
                .cv_points
                .len();
            let cv = dice.below(n);
            format!(
                r#"{{"op":"move_cv","id":{id},"cv_index":{cv},"cv_indices":[{cv}],"dx":0,"dy":0,"dz":{z},"soft":{}}}"#,
                dice.below(3)
            )
        }
        6 => format!(r#"{{"op":"duplicate","ids":[{id}],"dx":{x},"dy":{y},"dz":0}}"#),
        7 => format!(r#"{{"op":"delete","ids":[{id}]}}"#),
        8 => format!(r#"{{"op":"mirror","ids":[{id}],"plane":"yz"}}"#),
        9 => format!(
            r#"{{"op":"rename","id":{id},"name":"Part {}"}}"#,
            dice.below(99)
        ),
        10 => format!(r#"{{"op":"create_box","w":1,"h":1,"d":1,"x":{x},"y":{y},"z":{z}}}"#),
        11 => format!(r#"{{"op":"join_bodies","ids":[{id},{other}]}}"#),
        12 => format!(r#"{{"op":"unjoin_body","id":{id}}}"#),
        14 => format!(r#"{{"op":"flip_surface","ids":[{id}]}}"#),
        15 => format!(r#"{{"op":"untrim","ids":[{id},{other}]}}"#),
        13 => format!(r#"{{"op":"group","ids":[{id},{other}]}}"#),
        _ => {
            const TOOLS: [CreateTool; 14] = [
                CreateTool::SurfaceFillet,
                CreateTool::FreeformBlend,
                CreateTool::Match,
                CreateTool::Smooth,
                CreateTool::EnergyPatch,
                CreateTool::ExtendSurface,
                CreateTool::RebuildSurface,
                CreateTool::Symmetry,
                CreateTool::Thicken,
                CreateTool::OffsetSurface,
                CreateTool::SurfaceCurves,
                CreateTool::DivideSurface,
                CreateTool::TubeOffset,
                CreateTool::TrimSurface,
            ];
            app.selected_ids = vec![id];
            if other != id {
                app.selected_ids.push(other);
            }
            app.params.line_way = ["u", "v", "both"][dice.below(3)].into();
            app.params.divide_do = ["split", "points"][dice.below(2)].into();
            app.params.lines_live = dice.below(2) == 0;
            app.open_tool(TOOLS[dice.below(TOOLS.len())]);
            app.params.line_at = [dice.next(), dice.next()];
            let json = app.live_command_json().map(|c| c.1);
            app.create_tool = None;
            json?
        }
    })
}

#[test]
fn long_sessions_can_be_undone_saved_and_run_again() {
    let rounds = std::env::var("AETHER_STRESS").map_or(2, |n| n.parse().unwrap());
    let mut bad = Vec::new();
    let mut worked = std::collections::BTreeMap::<String, [usize; 2]>::new();
    for round in 0..rounds {
        let mut dice = Dice(0x9E37_79B9_7F4A_7C15 ^ (round as u64 + 1) << 21);
        let mut app = StudioApp::new_headless();
        app.exec_cmd(r#"{"op":"preset","preset":"surface_tools"}"#, false);
        with_links(&mut app, round + 2);
        let mut states = vec![state(&app)];
        let mut done: Vec<String> = Vec::new();
        for _ in 0..24 {
            let Some(json) = something(&mut app, &mut dice) else {
                continue;
            };
            let before = (state(&app), app.doc.undo_depth());
            let ok = app.exec_cmd(&json, false);
            let now = state(&app);
            worked.entry(json_str(&json, "op", "")).or_default()[usize::from(!ok)] += 1;
            let log = |bad: &mut Vec<String>, what: &str| {
                bad.push(format!(
                    "{round}: {what}\n    {}\n  > {json}",
                    done.join("\n    ")
                ));
            };
            if !ok {
                if app.toast.starts_with("Kernel operation") {
                    log(&mut bad, "stopped the program");
                }
                if now != before.0 {
                    log(&mut bad, "failed and yet changed something");
                }
                continue;
            }
            if app.doc.undo_depth() != before.1 + 1 && before.1 < 32 {
                log(&mut bad, "is not one step to undo");
                break;
            }
            app.exec_cmd(r#"{"op":"undo"}"#, false);
            if state(&app) != before.0 {
                log(&mut bad, "undo leaves something else");
                break;
            }
            app.exec_cmd(r#"{"op":"redo"}"#, false);
            if state(&app) != now {
                log(&mut bad, "redo leaves something else");
                break;
            }
            let mut again = app.doc.clone();
            again.rebuild_features(&app.eng.formulas);
            if let Some(d) = difference(&app.doc, &again) {
                log(&mut bad, &format!("run again: {d}"));
                break;
            }
            done.push(json);
            states.push(now);
        }
        let file = encode_project(&app.doc, &app.cam, &app.named_views, &app.eng);
        let mut other = StudioApp::new_headless();
        other.load_project_bytes("Session", &file).unwrap();
        if state(&other) != state(&app) {
            bad.push(format!(
                "{round}: the file has something else\n    {}",
                done.join("\n    ")
            ));
        }
        while app.doc.undo_depth() > 1 && states.len() > 1 {
            states.pop();
            app.exec_cmd(r#"{"op":"undo"}"#, false);
            if Some(&state(&app)) != states.last() {
                bad.push(format!(
                    "{round}: undoing all goes wrong at {}",
                    states.len()
                ));
                break;
            }
        }
    }
    if rounds > 2 {
        eprintln!("worked and failed: {worked:?}");
    }
    // Most of it has to work, or nothing was tried.
    let sum = |k: usize| worked.values().map(|w| w[k]).sum::<usize>();
    assert!(sum(0) > sum(1), "worked and failed: {worked:?}");
    assert!(
        bad.is_empty(),
        "{} problems\n{}",
        bad.len(),
        bad.join("\n\n")
    );
}
