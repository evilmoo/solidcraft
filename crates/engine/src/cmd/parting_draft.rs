//! Parting Draft (`solid.parting_draft`, #12626): drafts every wall of a body away from a
//! parting plane, on both sides, with no face picking. One feature in the timeline
//! (`FeatureKind::PartingDraft`); what it builds, and which faces it drafts, leaves alone or
//! refuses, is in `solidcraft_doc::parting_draft`. The faces are sorted again on every rebuild.
use serde_json::Value;
use solidcraft_doc::expr::Kind;
use solidcraft_doc::{BodyName, Dir, FeatureKind, PartingMethod};
use solidcraft_geom::prelude::*;

use super::CommandSpec;
use crate::params::{bad, bool_, req_expr, str_};
use crate::schema::features::FeatureResult;
use crate::schema::parting_draft::PartingDraftParams;
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<PartingDraftParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] =
    &[CommandSpec::new("solid.parting_draft", "Parting Draft", crate::checked!("solid.parting_draft", parting_draft))
        .begins_edit()
        .at("SOLID", "MODIFY")
        .icon("draft")
        .contract(&CONTRACT)
        .output(output_schema_for::<FeatureResult>)
        .params(concat!(
            "plane: XY|XZ|YZ|plane name|{origin, normal} (the parting plane; each side is drafted away from it; a plane that misses ",
            "the body is refused, one on a face of it (a flat-back pattern) drafts the whole body away from it); ",
            "angle: expr; ",
            "method?: enlarge|shrink (enlarge, the default: both sides grow to one outline at the parting line and the taller ",
            "side's far end keeps its size, adding material; shrink: the walls keep their size at the parting line and get smaller ",
            "toward the far ends, removing material); ",
            "split?: bool (keep the two sides as separate bodies; default false); ",
            "body_names?: [name on the normal's side, name on the other side] (with split; default `<body> (pos)`, `<body> (neg)`); ",
            "body? (default: the only body). ",
            "Walls are planes along the plane's normal and cylinders and cones around it; planes across it and rounds whose axis ",
            "lies in the plane are left alone; any other face is refused by name (round edges across the pull after the draft). ",
            "Pieces of walls the plane cuts are named `<face>#[F<n>:split:pos]` and `…:split:neg`; with split, each side's ",
            "parting face is `F<n>:parting`."
        ))];

fn parting_draft(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "solid.parting_draft";
    let angle = req_expr(cmd, p, "angle")?;
    super::features::check_expr(s, &angle, Kind::Angle, cmd, "angle")?;
    // Angles evaluate to radians.
    let degrees = s.doc.eval(&angle, Kind::Angle).map_err(|e| bad(cmd, format!("angle: {e}")))?.to_degrees();
    if !(degrees.is_finite() && degrees > 0.0 && degrees < 45.0) {
        return Err(bad(cmd, "`angle` must be more than 0 deg and less than 45 deg"));
    }
    let method = match str_(p, "method") {
        None | Some("enlarge") => PartingMethod::Enlarge,
        Some("shrink") => PartingMethod::Shrink,
        Some(other) => return Err(bad(cmd, format!("unknown method `{other}` (enlarge or shrink)"))),
    };
    let split = bool_(p, "split").unwrap_or(false);
    let plane = super::features::plane_param_named(s, p.get("plane"), cmd, "plane")?;
    // The plane's normal as it is now names the two sides from here on.
    let (vals, _) = s.doc.param_values();
    let normal = s.doc.resolve_plane_in(&vals, &plane, 0, s.active_component, Some(&s.model.state()))?.normal();
    let body = match str_(p, "body") {
        Some(b) if s.model.state().body(b).is_none() => return Err(bad(cmd, format!("no body `{b}`"))),
        Some(b) => Some(BodyName(b.to_string())),
        None => match s.model.state().bodies.len() {
            0 => return Err(bad(cmd, "there is no body to draft")),
            1 => None,
            _ => return Err(bad(cmd, "there are several bodies: give `body`")),
        },
    };
    super::features::add_feature(s, p, FeatureKind::PartingDraft { plane, angle, method, split, normal: Dir(normal), body })
}

#[cfg(test)]
#[path = "parting_draft_tests.rs"]
mod tests;
