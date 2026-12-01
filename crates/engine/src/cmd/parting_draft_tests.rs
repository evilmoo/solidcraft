use serde_json::{Value, json};

use crate::Session;

fn run(s: &mut Session, id: &str, p: Value) -> Value {
    match s.execute(id, &p) {
        Ok(v) => v,
        Err(e) => panic!("{id} {p}: {e}"),
    }
}

/// The volume and bounding box of the only body.
fn measure(s: &mut Session) -> (f64, Vec<f64>, Vec<f64>, usize) {
    let m = run(s, "inspect.measure", json!({"summary": true}));
    let bodies = m["bodies"].as_array().expect("bodies");
    let b = &bodies[0];
    let v = |k: &str| b["bbox"][k].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect::<Vec<_>>();
    (b["volume_mm3"].as_f64().expect("volume"), v("min"), v("max"), bodies.len())
}

/// Simpson's rule on [a, b]: exact for the cubics below, and close for the pad's arcs.
fn integrate(f: impl Fn(f64) -> f64, a: f64, b: f64) -> f64 {
    let n = 2000;
    let h = (b - a) / n as f64;
    let mut sum = f(a) + f(b);
    for i in 1..n {
        sum += f(a + i as f64 * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
    }
    sum * h / 3.0
}

fn t3() -> f64 {
    3f64.to_radians().tan()
}

fn block() -> Session {
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 30, "center": [0, 0, 0], "body_name": "Part"}));
    s
}

/// A 40 × 30 × 30 box across the XY plane: each half tapers away from it. With the size kept at
/// the parting line, a cross-section `z` from it is (40 − 2zt) × (30 − 2zt); with the size kept at
/// the ends, (40 + 2(15 − z)t) × (30 + 2(15 − z)t).
#[test]
fn a_box_across_the_parting_plane_tapers_away_from_it_on_both_sides() {
    let t = t3();
    for (keep, grow) in [("parting_line", false), ("ends", true)] {
        let mut s = block();
        let r = run(&mut s, "solid.parting_draft", json!({"plane": "XY", "angle": "3 deg", "keep": keep}));
        assert_eq!(r["sides"], json!(2), "{r}");
        assert_eq!(r["walls"], json!(4), "{r}");
        let (v, min, max, n) = measure(&mut s);
        assert_eq!(n, 1, "the halves are joined again");
        let d = |z: f64| if grow { -(15.0 - z) * t } else { z * t };
        let want = 2.0 * integrate(|z| (40.0 - 2.0 * d(z)) * (30.0 - 2.0 * d(z)), 0.0, 15.0);
        assert!((v - want).abs() < 1e-3, "{keep}: {v} against {want}");
        let x = if grow { 20.0 + 15.0 * t } else { 20.0 };
        assert!((max[0] - x).abs() < 1e-6 && (min[0] + x).abs() < 1e-6, "{keep}: the widest section is at the parting line: {min:?} {max:?}");
        assert!((max[2] - 15.0).abs() < 1e-6 && (min[2] + 15.0).abs() < 1e-6, "{keep}: the ends stay where they were");
    }
}

/// An obround pad lying across the plane, its round ends' axes in the plane: the ends have natural
/// draft and are left alone; only the flat sides (y = ±4) are drafted. A section `z` from the
/// plane is the obround's width there, 18 + 2√(36 − z²), times the sides' distance apart.
#[test]
fn a_round_whose_axis_lies_in_the_parting_plane_is_left_alone() {
    let t = t3();
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 18, "width": 8, "height": 12, "center": [0, 0, 0], "body_name": "Part"}));
    for x in [9, -9] {
        run(&mut s, "solid.cylinder", json!({"radius": 6, "height": 8, "base": [x, -4, 0], "axis": "Y", "operation": "join", "targets": ["Part"]}));
    }
    let r = run(&mut s, "solid.parting_draft", json!({"plane": "XY", "angle": 3, "keep": "parting_line"}));
    assert_eq!(r["walls"], json!(2), "{r}");
    assert!(!r["natural_draft"].as_array().unwrap().is_empty(), "{r}");
    let (v, min, max, _) = measure(&mut s);
    let want = 2.0 * integrate(|z| (18.0 + 2.0 * (36.0 - z * z).max(0.0).sqrt()) * (8.0 - 2.0 * z * t), 0.0, 6.0);
    assert!((v - want).abs() < 1e-2, "{v} against {want}");
    assert!((max[0] - 15.0).abs() < 1e-6 && (min[0] + 15.0).abs() < 1e-6, "the round ends are where they were");
}

/// Rounds on the vertical edges run along the pull: they are walls, and become cones. A section
/// is the rounded rectangle offset in by d = zt, its corners' radius 5 − d.
#[test]
fn rounds_along_the_pull_are_drafted_with_the_walls() {
    let t = t3();
    let mut s = block();
    run(&mut s, "solid.fillet", json!({"edges": [[20, 15, 0], [-20, 15, 0], [20, -15, 0], [-20, -15, 0]], "radius": 5}));
    let r = run(&mut s, "solid.parting_draft", json!({"plane": "XY", "angle": 3}));
    assert_eq!(r["walls"], json!(8), "{r}");
    assert_eq!(r["keep"], json!("ends"), "adding material is the default");
    let (v, ..) = measure(&mut s);
    let a = |d: f64| (40.0 - 2.0 * d) * (30.0 - 2.0 * d) - (4.0 - std::f64::consts::PI) * (5.0 - d).powi(2);
    let want = 2.0 * integrate(|z| a(-(15.0 - z) * t), 0.0, 15.0);
    assert!((v - want).abs() < 1e-3, "{v} against {want}");
}

/// A round along a top edge runs across the pull, and the kernel can't remake it on a drafted
/// wall: it is refused by name before anything changes, with the way round it.
#[test]
fn a_round_across_the_pull_is_refused_by_name_and_nothing_changes() {
    let mut s = block();
    run(&mut s, "solid.fillet", json!({"edges": [[20, 0, 15]], "radius": 3}));
    let (before, ..) = measure(&mut s);
    let features = s.doc.features.len();
    let e = s.execute("solid.parting_draft", &json!({"plane": "XY", "angle": 3})).expect_err("refused").to_string();
    assert!(e.contains("can't draft this face yet") && e.contains("after the draft"), "{e}");
    assert_eq!(s.doc.features.len(), features, "nothing was added");
    assert_eq!(measure(&mut s).0, before);
}

/// A body on one side of the plane is drafted whole, pulled away from the plane, with no split.
#[test]
fn a_body_on_one_side_of_the_plane_is_drafted_whole() {
    let t = t3();
    let mut s = Session::default();
    run(&mut s, "solid.box", json!({"length": 40, "width": 30, "height": 20, "corner": [-20, -15, 0], "body_name": "Part"}));
    let r = run(&mut s, "solid.parting_draft", json!({"plane": "XY", "angle": 3, "keep": "parting_line"}));
    assert_eq!(r["sides"], json!(1), "{r}");
    let (v, ..) = measure(&mut s);
    let want = integrate(|z| (40.0 - 2.0 * z * t) * (30.0 - 2.0 * z * t), 0.0, 20.0);
    assert!((v - want).abs() < 1e-3, "{v} against {want}");
}

#[test]
fn bad_parameters_are_refused() {
    for (p, want) in [
        (json!({"plane": "XY", "angle": 0}), "more than 0 deg"),
        (json!({"plane": "XY", "angle": 50}), "less than 45 deg"),
        (json!({"plane": "XY", "angle": 3, "keep": "middle"}), "unknown keep"),
        (json!({"plane": "XY", "angle": 3, "body": "Nope"}), "no body"),
    ] {
        let mut s = block();
        let e = s.execute("solid.parting_draft", &p).expect_err("refused").to_string();
        assert!(e.contains(want), "{p}: {e}");
    }
}

/// The split, both drafts and the join are one step: one undo takes them all back.
#[test]
fn one_undo_takes_the_whole_parting_draft_back() {
    let mut s = block();
    let features = s.doc.features.len();
    let (before, ..) = measure(&mut s);
    run(&mut s, "solid.parting_draft", json!({"plane": "XY", "angle": 3}));
    assert_eq!(s.doc.features.len(), features + 4, "a split, two drafts and a join");
    run(&mut s, "edit.undo", json!({}));
    assert_eq!(s.doc.features.len(), features);
    let (after, _, _, n) = measure(&mut s);
    assert_eq!((after, n), (before, 1));
}
