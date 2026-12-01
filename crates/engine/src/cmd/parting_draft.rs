//! Parting Draft (`solid.parting_draft`), a prototype: drafts every wall of a body away from a
//! parting plane, on both sides, with no face picking (#12626).
//!
//! It is built from existing features, run as one step: Split Body at the parting plane, a Draft
//! of each half's walls (pulled away from the plane), and a Combine that joins the halves again.
//! Drafting the halves separately is what makes it work: drafting split faces one side at a time
//! leaves a gap at the parting line, which the kernel refuses.
//!
//! Faces are sorted by their exact surface against the pull (the plane's normal):
//! - walls, drafted: planes along the pull, and cylinders and cones whose axis runs along it;
//! - left alone: planes across the pull (tops, bottoms, the parting caps), and round faces whose
//!   axis lies in the parting plane (natural draft: at φ round from the parting line they already
//!   have φ of draft);
//! - refused, by name: everything else, such as a round running across the pull along a top
//!   edge. The kernel cannot remake a round on a drafted flat wall yet; round those edges after
//!   the draft.
use serde_json::{Value, json};
use solidcore_record::{Plane, Vec3};
use solidcraft_doc::expr::Kind;
use solidcraft_geom::prelude::*;
use solidcraft_kernel::FaceSurface;

use super::CommandSpec;
use crate::params::{bad, req_expr, str_};
use crate::schema::parting_draft::{PartingDraftParams, PartingDraftResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

const CONTRACT: TypedContract<PartingDraftParams> = TypedContract::new();

/// How close to square (as the sine of the angle) a surface must be to the pull to count as
/// along it or across it.
const SQUARE: f64 = 1e-6;
/// How close (mm) a round's axis must come to the parting plane to have natural draft.
const ON_PLANE: f64 = 1e-6;

pub static COMMANDS: &[CommandSpec] =
    &[CommandSpec::new("solid.parting_draft", "Parting Draft", crate::checked!("solid.parting_draft", parting_draft))
        .begins_edit()
        .at("SOLID", "MODIFY")
        .icon("draft")
        .contract(&CONTRACT)
        .output(output_schema_for::<PartingDraftResult>)
        .params(concat!(
            "plane: XY|XZ|YZ|plane name|{origin, normal} (the parting plane; each side is pulled away from it); ",
            "angle: expr; ",
            "keep?: ends|parting_line (where the walls keep their size: at the far ends, so the draft adds material (default), ",
            "or at the parting line, so it removes material); ",
            "body? (default: the only body). ",
            "Prototype: it adds a Split Body, a Draft for each side and a Combine. Walls are planes along the plane's normal and ",
            "cylinders and cones around it; planes across it and rounds whose axis lies in the plane are left alone; any other ",
            "face is refused by name (round edges across the pull after the draft)."
        ))];

/// Where the walls keep their size.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Keep {
    Ends,
    PartingLine,
}

/// What the draft does with one face.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Role {
    Wall,
    Leave,
    NaturalDraft,
    Refuse,
}

/// Sorts a face by its exact surface against the pull `n` (unit) and the parting plane.
fn role(surface: Option<FaceSurface>, n: Vec3, plane: &Plane) -> Role {
    let along = |axis: Vec3| axis.cross(n).len() < SQUARE;
    let across = |axis: Vec3| axis.dot(n).abs() < SQUARE;
    match surface {
        Some(FaceSurface::Plane { normal, .. }) => {
            let normal = Vec3::from(normal);
            if across(normal) {
                Role::Wall
            } else if along(normal) {
                Role::Leave
            } else {
                Role::Refuse
            }
        }
        Some(FaceSurface::Cylinder { origin, axis, .. }) => {
            let axis = Vec3::from(axis);
            if along(axis) {
                Role::Wall
            } else if across(axis) && plane.height(origin).abs() < ON_PLANE {
                Role::NaturalDraft
            } else {
                Role::Refuse
            }
        }
        Some(FaceSurface::Cone { axis, .. }) if along(Vec3::from(axis)) => Role::Wall,
        Some(FaceSurface::Sphere { center, .. }) if plane.height(center).abs() < ON_PLANE => Role::NaturalDraft,
        _ => Role::Refuse,
    }
}

/// The faces of `body` by role: (walls, natural draft, refused), as face names.
fn sort_faces(s: &Session, body: &str, n: Vec3, plane: &Plane, cmd: &str) -> Result<(Vec<String>, Vec<String>, Vec<String>)> {
    let st = s.world_state()?;
    let b = st.body(body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
    let names = solidcraft_doc::naming::face_names(b);
    let (mut walls, mut natural, mut refused) = (Vec::new(), Vec::new(), Vec::new());
    for (index, name) in names.iter().enumerate() {
        match role(solidcraft_kernel::face_surface(&b.body, index), n, plane) {
            Role::Wall => walls.push(name.clone()),
            Role::NaturalDraft => natural.push(name.clone()),
            Role::Refuse => refused.push(name.clone()),
            Role::Leave => {}
        }
    }
    Ok((walls, natural, refused))
}

/// The lowest and highest height of `body` above `plane`, from its exact bounds' corners.
fn heights(s: &Session, body: &str, plane: &Plane, cmd: &str) -> Result<(f64, f64)> {
    let st = s.world_state()?;
    let b = st.body(body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
    let bb = b.body.exact_bounds()?;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for i in 0..8 {
        let c = Vec3::new(
            if i & 1 == 0 { bb.min.x } else { bb.max.x },
            if i & 2 == 0 { bb.min.y } else { bb.max.y },
            if i & 4 == 0 { bb.min.z } else { bb.max.z },
        );
        let h = plane.height(c);
        lo = lo.min(h);
        hi = hi.max(h);
    }
    Ok((lo, hi))
}

fn run(s: &mut Session, id: &str, p: &Value) -> Result<Value> {
    let spec = super::find_command(id).ok_or_else(|| EngineError::UnknownCommand(id.into()))?;
    spec.run_nested(s, p)
}

fn parting_draft(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "solid.parting_draft";
    let angle = req_expr(cmd, p, "angle")?;
    super::features::check_expr(s, &angle, Kind::Angle, cmd, "angle")?;
    // Angles evaluate to radians.
    let degrees = s.doc.eval(&angle, Kind::Angle).map_err(|e| bad(cmd, format!("angle: {e}")))?.to_degrees();
    if !(degrees.is_finite() && degrees > 0.0 && degrees < 45.0) {
        return Err(bad(cmd, "`angle` must be more than 0 deg and less than 45 deg"));
    }
    let keep = match str_(p, "keep") {
        None | Some("ends") => Keep::Ends,
        Some("parting_line") => Keep::PartingLine,
        Some(other) => return Err(bad(cmd, format!("unknown keep `{other}` (ends or parting_line)"))),
    };
    let plane_ref = super::features::plane_param_named(s, p.get("plane"), cmd, "plane")?;
    let (vals, _) = s.doc.param_values();
    let plane = s.doc.resolve_plane_in(&vals, &plane_ref, 0, s.active_component, Some(&s.model.state()))?;
    let n = plane.normal();
    let body = match str_(p, "body") {
        Some(b) => b.to_string(),
        None => {
            let st = s.world_state()?;
            match st.bodies.as_slice() {
                [only] => only.name.clone(),
                [] => return Err(bad(cmd, "there is no body to draft")),
                _ => return Err(bad(cmd, "there are several bodies: give `body`")),
            }
        }
    };
    let base = str_(p, "name").unwrap_or("Parting Draft").to_string();

    // Refuse before changing anything: the whole body's faces, sorted.
    let (walls, natural, refused) = sort_faces(s, &body, n, &plane, cmd)?;
    if !refused.is_empty() {
        return Err(bad(
            cmd,
            format!(
                "can't draft {} yet: {}. Rounds across the pull (along a top or bottom edge) can't follow a drafted wall yet: suppress them, draft, then add them after the draft",
                if refused.len() == 1 { "this face" } else { "these faces" },
                refused.join(", ")
            ),
        ));
    }
    if walls.is_empty() {
        return Err(bad(cmd, "the body has no walls to draft: no planes along the plane's normal, and no cylinders or cones around it"));
    }

    // The sides: split where the plane crosses the body; a body on one side is drafted whole.
    let (lo, hi) = heights(s, &body, &plane, cmd)?;
    let crosses = lo < -ON_PLANE && hi > ON_PLANE;
    let mut halves = vec![body.clone()];
    if crosses {
        let split = run(s, "solid.split_body", &json!({"body": body, "plane": plane_ref_json(&plane), "name": format!("{base} split")}))?;
        let made = split.get("created_bodies").and_then(Value::as_array).and_then(|a| a.first()).and_then(Value::as_str);
        let other = made.ok_or_else(|| bad(cmd, "the split made no second half"))?;
        halves.push(other.to_string());
    }

    let mut drafted = 0usize;
    for half in &halves {
        let (lo, hi) = heights(s, half, &plane, cmd)?;
        let side = if hi > -lo { 1.0 } else { -1.0 };
        let pull = n * side;
        let (faces, _, _) = sort_faces(s, half, n, &plane, cmd)?;
        if faces.is_empty() {
            continue;
        }
        let neutral = match keep {
            Keep::PartingLine => plane.origin,
            Keep::Ends => plane.origin + n * if side > 0.0 { hi } else { lo },
        };
        let tag = if side > 0.0 { "above" } else { "below" };
        run(
            s,
            "solid.draft",
            &json!({
                "faces": faces,
                "angle": angle,
                "neutral": {"origin": [neutral.x, neutral.y, neutral.z], "normal": [pull.x, pull.y, pull.z]},
                "pull": [pull.x, pull.y, pull.z],
                "body": half,
                "name": format!("{base} {tag}"),
            }),
        )?;
        drafted += faces.len();
    }
    if let [first, second] = halves.as_slice() {
        run(s, "solid.combine", &json!({"target": first, "tools": [second], "operation": "join", "name": format!("{base} join")}))?;
    }
    let st = s.world_state()?;
    let bodies: Vec<String> = st.bodies.iter().map(|b| b.name.clone()).collect();
    Ok(json!({
        "body": body,
        "bodies": bodies,
        "sides": halves.len(),
        "walls": walls.len(),
        "drafted_faces": drafted,
        "natural_draft": natural,
        "keep": if keep == Keep::Ends { "ends" } else { "parting_line" },
    }))
}

/// The plane as `{origin, normal}` parameters.
fn plane_ref_json(plane: &Plane) -> Value {
    let (o, n) = (plane.origin, plane.normal());
    json!({"origin": [o.x, o.y, o.z], "normal": [n.x, n.y, n.z]})
}

#[cfg(test)]
#[path = "parting_draft_tests.rs"]
mod tests;
