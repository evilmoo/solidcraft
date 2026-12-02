//! Parting Draft (#12626): every wall of a body drafted away from a parting plane, on both sides,
//! with no face picking (`FeatureKind::PartingDraft`).
//!
//! Faces are sorted by their exact surface against the plane's normal ([`role`]):
//! - walls, drafted: planes along the normal, and cylinders and cones whose axis runs along it;
//! - left alone: planes across the normal (tops, bottoms), and rounds whose axis lies in the
//!   parting plane (natural draft: at φ round from the parting line they already have φ);
//! - refused, by name: everything else, such as a round running across the pull along a top
//!   edge, which the kernel cannot remake on a drafted flat wall yet.
//!
//! The body is cut at the plane, each side's walls are drafted away from it, and the sides are
//! joined again (or kept apart with `split`). Drafting the sides separately is what works:
//! drafting split faces one side at a time leaves a gap at the parting line, which the kernel
//! refuses. A plane that misses the body is an error; one on a face of it (a flat-back pattern)
//! drafts the whole body away from it.
//!
//! Methods:
//! - Shrink: each side's walls keep their size at the parting line (neutral plane there).
//! - Enlarge: both sides grow to one outline at the parting line, the taller side's height `H`
//!   times tan(angle). Each side's neutral plane is `H` from the parting plane on its side: the
//!   taller side's far end, and for the shorter side a plane beyond its end. The taller side's
//!   far end keeps its size; the shorter side's end comes out oversize. There is never a step.
use std::collections::{BTreeMap, BTreeSet};

use solidcore_record::{Plane, Vec3};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::history::{FaceOrigin, History};
use solidcraft_kernel::{self as kernel, FaceSurface};

use crate::expr::{Kind, Value};
use crate::lineage::Traced;
use crate::{BodyName, DocError, Document, Feature, ModelBody, ModelState, PartingMethod, PlaneRef, Result};

/// How close to square (as the sine of the angle) a surface must be to the normal to count as
/// along it or across it.
const SQUARE: f64 = 1e-6;

/// What the draft does with one face.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    /// Drafted.
    Wall,
    /// Left alone: a plane across the normal.
    Leave,
    /// Left alone: a round whose axis lies in the parting plane.
    NaturalDraft,
    /// Refused by name.
    Refuse,
}

/// Sorts a face by its exact surface against the unit normal `n` of the parting plane `plane`.
/// `on_plane` is how close (mm) a round's axis must come to the plane to have natural draft.
pub fn role(surface: Option<FaceSurface>, n: Vec3, plane: &Plane, on_plane: f64) -> Role {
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
            } else if across(axis) && plane.height(origin).abs() < on_plane {
                Role::NaturalDraft
            } else {
                Role::Refuse
            }
        }
        Some(FaceSurface::Cone { axis, .. }) if along(Vec3::from(axis)) => Role::Wall,
        Some(FaceSurface::Sphere { center, .. }) if plane.height(center).abs() < on_plane => Role::NaturalDraft,
        _ => Role::Refuse,
    }
}

/// (POC, `full_round_follow`) Whether face `k` of `b` is a full-round end: a cylinder whose axis
/// runs across the pull, off the parting plane, with two of the body's walls (planes along the
/// pull) tangent to it, from exact surfaces.
#[cfg(feature = "full_round_follow")]
fn full_round_end(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64) -> bool {
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.dot(n).abs() >= SQUARE {
        return false;
    }
    let tangent = (0..b.face_count())
        .filter(|&j| j != k && role(kernel::face_surface(b, j), n, plane, on_plane) == Role::Wall)
        .filter(|&j| match kernel::face_surface(b, j) {
            Some(FaceSurface::Plane { normal, point }) => {
                let normal = Vec3::from(normal);
                normal.dot(axis).abs() < SQUARE && ((origin - point).dot(normal).abs() - radius).abs() < 1e-7 * radius.max(1.0)
            }
            _ => false,
        })
        .count();
    tangent >= 2
}

/// The faces of `b` with role `want`, by number.
fn faces_with(b: &kernel::Body, n: Vec3, plane: &Plane, on_plane: f64, want: Role) -> Vec<usize> {
    (0..b.face_count()).filter(|&k| role(kernel::face_surface(b, k), n, plane, on_plane) == want).collect()
}

/// The lowest and highest height of `b` above `plane`, from its exact bounds' corners.
fn heights(b: &kernel::Body, plane: &Plane) -> Result<(f64, f64)> {
    let bb = b.exact_bounds()?;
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

/// Whether `plane` only touches `b`, on one side of it (a flat-back pattern): it neither crosses
/// the body nor misses it.
pub fn lies_on_a_face(b: &kernel::Body, plane: &Plane) -> bool {
    let on_plane = (b.size() * 1e-9).max(1e-9);
    let Ok((lo, hi)) = heights(b, plane) else { return false };
    let reaches = lo <= on_plane && hi >= -on_plane;
    let crosses = lo < -on_plane && hi > on_plane;
    reaches && !crosses
}

/// `plane` turned to face `side` (+1 its own way, −1 the other).
fn facing(plane: &Plane, side: f64) -> Plane {
    if side > 0.0 { *plane } else { Plane { y: plane.y * -1.0, ..*plane } }
}

/// How many faces of `b` lie in `plane` (planar, square to it, on it).
fn faces_in(b: &kernel::Body, plane: &Plane, on_plane: f64) -> usize {
    let n = plane.normal();
    (0..b.face_count())
        .filter(|&k| match kernel::face_surface(b, k) {
            Some(FaceSurface::Plane { normal, point }) => Vec3::from(normal).cross(n).len() < SQUARE && plane.height(point).abs() < on_plane,
            _ => false,
        })
        .count()
}

/// A free body name: `want`, or with `'` added until no body has it.
fn free_name(st: &ModelState, want: String) -> String {
    let mut name = want;
    while st.body(&name).is_some() {
        name.push('\'');
    }
    name
}

/// The face of operand `operand` that face `face` of a result came from, when it came from that
/// one face alone (a face kept, trimmed, tilted or offset).
fn from_face(h: Option<&History>, face: usize, operand: usize) -> Option<usize> {
    let prov = h?.faces.get(face)?;
    let mut src = prov.origins.iter().filter_map(|o| match *o {
        FaceOrigin::Face { operand: op, face } | FaceOrigin::Offset { operand: op, face } if op == operand => Some(face),
        _ => None,
    });
    let first = src.next()?;
    src.all(|f| f == first).then_some(first)
}

/// The operands faces of a result came from, for face `face`.
fn operands_of(h: Option<&History>, face: usize) -> BTreeSet<usize> {
    h.and_then(|h| h.faces.get(face))
        .map(|prov| {
            prov.origins
                .iter()
                .filter_map(|o| match *o {
                    FaceOrigin::Face { operand, .. } | FaceOrigin::Offset { operand, .. } | FaceOrigin::Edge { operand, .. } => Some(operand),
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default()
}

/// One side of the parting plane: the cut, and the cut with its walls drafted.
struct Side {
    cut: Traced,
    drafted: Traced,
    /// Whether `drafted` is a draft of `cut` (false: it had no walls, and is `cut` itself).
    did_draft: bool,
}

impl Side {
    /// The face of the body before the feature that face `face` of `drafted` came from.
    fn input_face(&self, face: usize) -> Option<usize> {
        let in_cut = if self.did_draft { from_face(self.drafted.body.history(), face, 0)? } else { face };
        from_face(self.cut.body.history(), in_cut, 0)
    }

    /// The faces of the body before the feature that this side has a piece of.
    fn input_faces(&self) -> BTreeSet<usize> {
        (0..self.cut.body.face_count()).filter_map(|k| from_face(self.cut.body.history(), k, 0)).collect()
    }

    /// The side tag of each face of `drafted`: `role` for a piece of a face the parting plane
    /// cuts (one in `crossing`), `None` for any other face.
    fn pieces(&self, crossing: &BTreeSet<usize>, role: &str) -> Vec<Option<String>> {
        (0..self.drafted.body.face_count()).map(|k| self.input_face(k).filter(|j| crossing.contains(j)).map(|_| role.to_string())).collect()
    }
}

/// The part of `input` on one side of `plane` (`None` when nothing is there), with its history:
/// the face the cut leaves in the plane is named `F<feature>:parting`.
fn half(input: &Traced, plane: &Plane, positive: bool) -> Result<Option<Traced>> {
    let (part, tool) = kernel::half_space(&input.body, plane, positive)?;
    let Some(part) = part else { return Ok(None) };
    // The box's cap in the plane: its start cap on the positive side, its end cap on the other.
    let parting = Some("parting".to_string());
    let caps = if positive { [parting, None] } else { [None, parting] };
    let tool = crate::lineage::ProfileRoles { sketch: None, region: None, caps, cap_synonyms: Default::default(), thin: None }.tool(tool, None);
    Ok(Some(Traced::step(part, &[input, &tool])))
}

/// The kernel's refusal to draft `which`, in the user's words. With Shrink the likely cause
/// is an angle too steep for the body: a wall narrows to nothing before its far end. The kernel's
/// own words name its internal checks, which tell the user nothing.
fn refusal(e: kernel::KernelError, method: PartingMethod, which: &str) -> DocError {
    match (method, &e) {
        (PartingMethod::Shrink, kernel::KernelError::Failed(_) | kernel::KernelError::Invalid(_) | kernel::KernelError::TooLarge(_)) => {
            DocError::Invalid(format!(
                "can't draft {which} at this angle with Shrink: most likely a wall narrows to nothing before its far end. Use a smaller angle, or Enlarge"
            ))
        }
        _ => DocError::Kernel(e),
    }
}

/// Rebuilds a Parting Draft feature `f` in `st`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn evaluate(
    doc: &Document,
    vals: &BTreeMap<String, Value>,
    st: &mut ModelState,
    f: &Feature,
    plane: &PlaneRef,
    angle: &str,
    method: PartingMethod,
    split: bool,
    normal: Vec3,
    body: &Option<BodyName>,
) -> Result<()> {
    let a = crate::eval::val(vals, angle, Kind::Angle)?;
    if !(a > 0.0 && a < 45f64.to_radians()) {
        return Err(DocError::Invalid("the draft angle must be more than 0 deg and less than 45 deg".into()));
    }
    let pl = doc.resolve_plane_in(vals, plane, 0, f.component, Some(st))?;
    // The sides are named after the normal recorded when the feature was made.
    let pl = crate::eval::square_to_axes(&facing(&pl, if pl.normal().dot(normal) < 0.0 { -1.0 } else { 1.0 }));
    let n = pl.normal();
    let i = match body {
        Some(name) => st.bodies.iter().position(|b| &b.name == name).ok_or_else(|| DocError::Unknown(format!("body `{name}`")))?,
        None => match st.bodies.len() {
            1 => 0,
            0 => return Err(DocError::Invalid("there is no body to draft".into())),
            _ => return Err(DocError::Invalid("there are several bodies: name the one to draft".into())),
        },
    };
    let Some(mb) = st.bodies.get(i).cloned() else { return Err(DocError::Invalid("body".into())) };
    let on_plane = (mb.body.size() * 1e-9).max(1e-9);

    // Refuse before changing anything.
    let refused = faces_with(&mb.body, n, &pl, on_plane, Role::Refuse);
    // (POC, `full_round_follow`) a full-round end between two walls is left to the kernel's
    // draft, which gives it a new cylinder tangent to the drafted walls, keeping its tip.
    #[cfg(feature = "full_round_follow")]
    let refused: Vec<usize> = refused.into_iter().filter(|&k| !full_round_end(&mb.body, k, n, &pl, on_plane)).collect();
    if !refused.is_empty() {
        let names = crate::naming::face_names(&mb);
        let listed: Vec<String> = refused.iter().map(|&k| names.get(k).cloned().unwrap_or_else(|| format!("face {k}"))).collect();
        return Err(DocError::Invalid(format!(
            "can't draft {} yet: {}. Rounds across the pull (along a top or bottom edge) can't follow a drafted wall yet: suppress them, draft, then add them after the draft",
            if listed.len() == 1 { "this face" } else { "these faces" },
            listed.join(", ")
        )));
    }
    if faces_with(&mb.body, n, &pl, on_plane, Role::Wall).is_empty() {
        return Err(DocError::Invalid("the body has no walls to draft: no planes along the parting plane's normal, and no cylinders or cones around it".into()));
    }

    let (lo, hi) = heights(&mb.body, &pl)?;
    if lo > on_plane || hi < -on_plane {
        return Err(DocError::Invalid("the parting plane doesn't reach the body: pick a plane through it, or on one of its faces".into()));
    }
    let taller = hi.max(-lo);
    // Each side's neutral plane, facing away from the parting plane on that side.
    let neutral = |side: f64| {
        let d = match method {
            PartingMethod::Shrink => 0.0,
            PartingMethod::Enlarge => taller,
        };
        facing(&Plane { origin: pl.origin + n * (side * d), ..pl }, side)
    };
    let draft_side = |cut: Traced, side: f64, which: &str| -> Result<Side> {
        let walls = faces_with(&cut.body, n, &pl, on_plane, Role::Wall);
        if walls.is_empty() {
            return Ok(Side { drafted: cut.clone(), cut, did_draft: false });
        }
        let drafted = kernel::draft_faces(&cut.body, &walls, &neutral(side), n * side, a).map_err(|e| refusal(e, method, which))?;
        Ok(Side { drafted: Traced::step(drafted, &[&cut]), cut, did_draft: true })
    };
    let input = mb.traced();

    // A flat-back pattern: the plane lies on a face; the whole body is drafted away from it.
    if lo >= -on_plane || hi <= on_plane {
        let side = if hi > on_plane { 1.0 } else { -1.0 };
        // Nothing is cut, so every wall keeps its name.
        let made = draft_side(input, side, "the walls")?;
        if let Some(slot) = st.bodies.get_mut(i) {
            *slot = mb.remade(made.drafted);
        }
        return Ok(());
    }

    let cut = |positive: bool| -> Result<Traced> {
        half(&input, &pl, positive)?.ok_or_else(|| DocError::Invalid("the parting plane left nothing on one side".into()))
    };
    let pos = draft_side(cut(true)?, 1.0, "the walls on the pos side")?;
    let neg = draft_side(cut(false)?, -1.0, "the walls on the neg side")?;
    // The faces the plane cuts: those with a piece on each side. Only their pieces get side tags
    // (`#[F<n>:split:pos]`); a wall on one side is only tilted and keeps its name.
    let crossing: BTreeSet<usize> = pos.input_faces().intersection(&neg.input_faces()).copied().collect();

    if split {
        let named = |k: usize, fallback: String| -> String {
            f.body_names.get(k).filter(|n| !n.trim().is_empty()).cloned().unwrap_or(fallback)
        };
        // The same tags as when joined, so turning Split on or off renames no face.
        let pos_pieces = pos.pieces(&crossing, "pos");
        let neg_pieces = neg.pieces(&crossing, "neg");
        // Both sides are bodies this feature makes, the normal's side first: the names each
        // build leaves on the feature (`body_names`, one per body it made, in order) then
        // read back side by side on the next build.
        let names = [named(0, format!("{} (pos)", mb.name)), named(1, format!("{} (neg)", mb.name))];
        // In the body's place in the list, so the Browser keeps its order.
        st.bodies.remove(i);
        for (k, (want, made)) in names.into_iter().zip([pos.drafted.with_pieces(pos_pieces), neg.drafted.with_pieces(neg_pieces)]).enumerate() {
            let mut side = ModelBody::traced_new(free_name(st, want), made, f.id);
            side.component = mb.component;
            side.transferred = true;
            side.source_transform = mb.source_transform;
            st.bodies.insert((i + k).min(st.bodies.len()), side);
        }
        return Ok(());
    }

    let joined = kernel::boolean(&pos.drafted.body, &neg.drafted.body, kernel::BoolOp::Union)?
        .ok_or_else(|| DocError::Invalid("joining the two sides left nothing".into()))?;
    // Each face of the join from one side alone: that side's tag if the plane cut its face. A
    // face made from both sides (an untouched round across the plane, rejoined) keeps its name.
    let (pos_pieces, neg_pieces) = (pos.pieces(&crossing, "pos"), neg.pieces(&crossing, "neg"));
    let pieces: Vec<Option<String>> = (0..joined.face_count())
        .map(|k| {
            let from: Vec<usize> = operands_of(joined.history(), k).into_iter().collect();
            match from.as_slice() {
                [0] => from_face(joined.history(), k, 0).and_then(|m| pos_pieces.get(m).cloned().flatten()),
                [1] => from_face(joined.history(), k, 1).and_then(|m| neg_pieces.get(m).cloned().flatten()),
                _ => None,
            }
        })
        .collect();
    let joined = Traced::step(joined, &[&pos.drafted, &neg.drafted]).with_pieces(pieces);
    // The sides must meet on one outline: a new face in the parting plane is a step.
    if faces_in(&joined.body, &pl, on_plane) > faces_in(&mb.body, &pl, on_plane) {
        return Err(DocError::Invalid("the two sides don't meet on the same outline at the parting line: the draft would leave a step".into()));
    }
    if let Some(slot) = st.bodies.get_mut(i) {
        *slot = mb.remade(joined);
    }
    Ok(())
}
