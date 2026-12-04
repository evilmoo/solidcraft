//! Parting Draft (#12626): every wall of a body drafted away from a parting plane, on both sides,
//! with no face picking (`FeatureKind::PartingDraft`).
//!
//! Faces are sorted by their exact surface against the plane's normal ([`role`]):
//! - walls, drafted: planes along the normal, and cylinders and cones whose axis runs along it;
//! - left alone: planes across the normal (tops, bottoms), and cylinders, cones, rings and
//!   spheres cut through their axis or center by the parting plane (natural draft: at φ round
//!   from the parting line they already have φ);
//! - on each side, any other face that already leans away from the parting plane by at least
//!   the angle everywhere (a tapered plane, a cone, a dome) is left alone too, from the kernel's
//!   proved range of the face's normals; a wall cone that already has the angle keeps its taper;
//!   a round across the pull tangent to two planes that already have the angle (a full-round
//!   end that followed an earlier draft, or a round added after one) is left alone with them;
//! - refused, grouped by why and by the feature that made them: faces that lean back toward the
//!   parting plane by more than 0.01° (undercuts; less is taken as a drawing artefact), holes and inside rounds across the pull, planes and wall cones
//!   that lean away by less than the angle (drafted before at a smaller angle), and faces with
//!   less than the angle that can't follow a drafted wall yet, such as a round along a top edge.
//!   A wall cone's draft is read from one exact normal ([`cone_lean`]), not the kernel's range.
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

use serde::Serialize;

use solidcraft_geom::prelude::*;
use solidcraft_kernel::api::{Plane, Vec3};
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
        // A cone or ring whose axis lies in the plane is cut through its axis, like a cylinder.
        Some(FaceSurface::Cone { apex, axis, .. }) if across(Vec3::from(axis)) && plane.height(apex).abs() < on_plane => Role::NaturalDraft,
        Some(FaceSurface::Torus { center, axis, .. }) if across(Vec3::from(axis)) && plane.height(center).abs() < on_plane => Role::NaturalDraft,
        Some(FaceSurface::Sphere { center, .. }) if plane.height(center).abs() < on_plane => Role::NaturalDraft,
        _ => Role::Refuse,
    }
}

/// (POC, `full_round_follow`) Whether face `k` of `b` follows the drafted walls: a cylinder whose
/// axis runs across the pull, off the parting plane, tangent to two of the body's walls (planes
/// along the pull: a full-round end), or to one wall and another plane (a rounded corner, which
/// keeps its radius), from exact surfaces.
#[cfg(feature = "full_round_follow")]
fn full_round_end(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64) -> bool {
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.dot(n).abs() >= SQUARE {
        return false;
    }
    let tangent: Vec<usize> = (0..b.face_count())
        .filter(|&j| j != k)
        .filter(|&j| match kernel::face_surface(b, j) {
            Some(FaceSurface::Plane { normal, point }) => {
                let normal = Vec3::from(normal);
                normal.dot(axis).abs() < SQUARE && ((origin - point).dot(normal).abs() - radius).abs() < 1e-7 * radius.max(1.0)
            }
            _ => false,
        })
        .collect();
    let walls = tangent.iter().filter(|&&j| role(kernel::face_surface(b, j), n, plane, on_plane) == Role::Wall).count();
    // two walls (a full-round end), or one wall and a plane that stays (a rounded corner)
    walls >= 2 || (walls == 1 && tangent.len() >= 2)
}

/// (POC, `full_round_follow`) Whether face `k` of `b` is a round on a boss's top edge that
/// follows the boss's drafted side: a torus whose axis runs along the pull, tangent to a wall
/// that is a cylinder about the same axis (it becomes a cone) and to a plane square to the
/// axis that stays, from exact surfaces. Its tube keeps its radius and height and moves to
/// touch the cone.
#[cfg(feature = "full_round_follow")]
fn boss_round(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64) -> bool {
    let Some(FaceSurface::Torus { center, axis, major, minor }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.cross(n).len() >= SQUARE {
        return false;
    }
    let tol = 1e-7 * major.max(1.0);
    let mut side = false;
    let mut top = false;
    for j in (0..b.face_count()).filter(|&j| j != k) {
        match kernel::face_surface(b, j) {
            Some(FaceSurface::Cylinder { origin, axis: ca, radius }) if role(kernel::face_surface(b, j), n, plane, on_plane) == Role::Wall => {
                let off = origin - center;
                let coaxial = Vec3::from(ca).cross(axis).len() < SQUARE && (off - axis * off.dot(axis)).len() < tol;
                side |= coaxial && ((major - radius).abs() - minor).abs() < tol;
            }
            Some(FaceSurface::Plane { normal, point }) => {
                top |= Vec3::from(normal).cross(axis).len() < SQUARE && ((point - center).dot(axis).abs() - minor).abs() < tol;
            }
            _ => {}
        }
    }
    side && top
}

/// The exact range of angles between `p` and the normals of face `k` of `b`, when it is a
/// cylinder whose axis runs across `p`: the kernel's bound for a cylinder is taken over a ball
/// round the whole face and reaches past an arc's own normals (an arc tangent to one wall is
/// bounded as if it were the whole circle). On such a cylinder the point nearest a far point
/// straight out along `p` (or against it), at the station of a point on the face, is where the
/// face's normal comes nearest that direction (exact closest points), so those two normals
/// bound the face's. Other faces: the kernel's bound.
fn normal_range(b: &kernel::Body, k: usize, p: Vec3) -> Result<Option<[f64; 2]>> {
    if let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) {
        let axis = Vec3::from(axis);
        let across = p - axis * p.dot(axis);
        let len = across.len();
        if axis.dot(p).abs() < SQUARE && len > 0.0 {
            if let Some((at, _)) = normal_near(b, k, origin) {
                let station = origin + axis * (at - origin).dot(axis);
                let far = (radius + b.size()) * 1e3 / len;
                let toward = normal_near(b, k, station + across * far).map(|(_, n)| n.dot(p).clamp(-1.0, 1.0).acos());
                let against = normal_near(b, k, station - across * far).map(|(_, n)| n.dot(p).clamp(-1.0, 1.0).acos());
                if let (Some(x), Some(y)) = (toward, against) {
                    return Ok(Some([x.min(y), x.max(y)]));
                }
            }
        }
    }
    Ok(b.face_normal_angle_interval(k, p)?)
}

/// Whether face `k` of `b` is a plane within the undercut threshold of square to the pull `p`,
/// but not square: drawn a hair off (Leo: a plate tilted 0.005°).
fn nearly_square(b: &kernel::Body, k: usize, p: Vec3) -> bool {
    matches!(kernel::face_surface(b, k), Some(FaceSurface::Plane { normal, .. })
        if (SQUARE..UNDERCUT_SLACK.sin()).contains(&Vec3::from(normal).dot(p).abs()))
}

/// Whether face `k` of side `b` (pulled along `p`) is a plane square to the pull that faces back
/// toward the parting plane with material between them: the top of a window through a wall
/// (Leo's W-A). A ray from just under the face straight toward the plane (exact) meets a face
/// that looks back up at it (a floor) before the plane. A face open to the plane, like the
/// ceiling of a pocket cut from the parting face, meets none: the walls the ray runs along look
/// across it, not up.
fn overhang(b: &kernel::Body, k: usize, p: Vec3, plane: &Plane, on_plane: f64) -> bool {
    let Some(FaceSurface::Plane { normal, point }) = kernel::face_surface(b, k) else { return false };
    if Vec3::from(normal).dot(p) > -1.0 + SQUARE {
        return false;
    }
    let Some((at, _)) = normal_near(b, k, point) else { return false };
    let reach = plane.height(at).abs();
    if reach <= on_plane {
        return false;
    }
    let eps = (b.size() * 1e-6).max(1e-6);
    let from = at - p * eps;
    let Ok(hits) = b.face_hits_by_ray([from.x, from.y, from.z], [-p.x, -p.y, -p.z]) else { return false };
    hits.iter().any(|h| {
        let at = Vec3::new(h.point[0], h.point[1], h.point[2]);
        h.distance > eps && h.distance < reach - on_plane && b.face_normal_at(h.face, at).ok().flatten().is_some_and(|n| n.dot(p) > 1e-6)
    })
}

/// Whether kept face `k` of side `b` is tangent to a wall that is drafted (a wall not in
/// `kept`), from exact surfaces: a kept round beside a drafted plane, a kept plane beside a
/// drafted round, a kept ring beside a drafted boss side or the plane on its top.
fn tangent_to_a_drafted_wall(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64, kept: &BTreeSet<usize>) -> bool {
    let walls: Vec<usize> = faces_with(b, n, plane, on_plane, Role::Wall).into_iter().filter(|j| *j != k && !kept.contains(j)).collect();
    let near = |d: f64, r: f64| (d - r).abs() < 1e-7 * r.max(1.0);
    let surf = kernel::face_surface(b, k);
    walls.iter().any(|&j| match (surf, kernel::face_surface(b, j)) {
        (Some(FaceSurface::Cylinder { origin, axis, radius }), Some(FaceSurface::Plane { normal, point })) => {
            let normal = Vec3::from(normal);
            normal.dot(Vec3::from(axis)).abs() < SQUARE && near((origin - point).dot(normal).abs(), radius)
        }
        (Some(FaceSurface::Plane { normal, point }), Some(FaceSurface::Cylinder { origin, axis, radius })) => {
            let normal = Vec3::from(normal);
            normal.dot(Vec3::from(axis)).abs() < SQUARE && near((origin - point).dot(normal).abs(), radius)
        }
        (Some(FaceSurface::Torus { center, axis, major, minor }), Some(FaceSurface::Cylinder { origin, axis: ca, radius })) => {
            let axis = Vec3::from(axis);
            let off = origin - center;
            Vec3::from(ca).cross(axis).len() < SQUARE
                && (off - axis * off.dot(axis)).len() < 1e-7 * major.max(1.0)
                && near((major - radius).abs(), minor)
        }
        (Some(FaceSurface::Torus { center, axis, minor, .. }), Some(FaceSurface::Plane { normal, point })) => {
            let axis = Vec3::from(axis);
            Vec3::from(normal).cross(axis).len() < SQUARE && near((point - center).dot(axis).abs(), minor)
        }
        _ => false,
    })
}

/// Why a face is refused, the worst first.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Why {
    /// Part of it leans back toward the parting plane.
    Undercut,
    /// Kept undrafted, but tangent to a wall that is drafted: it can't stay as drawn.
    KeptTangent,
    /// A hole or inside round whose axis runs across the pull.
    HoleAcross,
    /// A plane or a cone about the pull that leans away, but by less than the angle (drafted
    /// before, or a gentle slope): drafting a face already tilted isn't supported.
    DraftedLess,
    /// A plane within the undercut threshold of square to the pull but not exactly: the
    /// kernel's draft takes only walls exactly along the pull.
    NearlySquare,
    /// It has less than the draft angle somewhere and can't follow the drafted walls.
    TooLittle,
    /// Its draft can't be proved (a mesh body, or a surface the kernel can't bound).
    Unproved,
}

/// The smallest gap (radians) between a face's normals and the quarter turn that still counts
/// as the angle's draft: a face drafted by exactly the angle before keeps it.
const DRAFT_SLACK: f64 = 1e-9;

/// How far (radians) a face may lean back toward the parting plane before it counts as an
/// undercut: 0.01°. Below it the lean is a drawing artefact, not a shape (a sketch arc through a
/// rounded point, 24.495 for √600, meets its wall 0.0028° off tangent; Leo's E-2), well under
/// any casting tolerance (0.01° over 25 mm is 0.004 mm). The face is then judged as square to
/// the pull. A fixed POC value; the proposal's user-set undercut threshold is a separate idea.
const UNDERCUT_SLACK: f64 = 0.01 * std::f64::consts::PI / 180.0;

/// The least lean (radians) that counts as leaning away from the parting plane at all: for
/// telling a face drafted before at a smaller angle from one never drafted.
const LEANS_AWAY: f64 = 1e-6;

/// Whether face `k` of `b` leans away from the parting plane by at least `angle` everywhere,
/// pulled along `p`: every outward normal within a quarter turn less `angle` of the pull, from
/// the kernel's proved interval (exact surfaces, never the mesh).
fn has_draft(b: &kernel::Body, k: usize, p: Vec3, angle: f64) -> bool {
    if let Some(lean) = cone_lean(b, k, p) {
        return lean <= std::f64::consts::FRAC_PI_2 - angle + DRAFT_SLACK;
    }
    matches!(b.face_normal_angle_interval(k, p), Ok(Some([_, hi])) if hi <= std::f64::consts::FRAC_PI_2 - angle + DRAFT_SLACK)
}

/// A point of face `k` of `b` and the outward normal there, both exact (no mesh): the face's
/// point nearest `near`, by the kernel's minimum-distance solve. `None` where the kernel can't
/// say (a mesh body, no point found, no normal there).
fn normal_near(b: &kernel::Body, k: usize, near: Vec3) -> Option<(Vec3, Vec3)> {
    let found = b.closest_to_point(&[k], &[], [near.x, near.y, near.z]).ok().flatten()?;
    let at = Vec3::new(found.to[0], found.to[1], found.to[2]);
    let normal = b.face_normal_at(k, at).ok().flatten()?;
    Some((at, normal))
}

/// For a cone whose axis runs along the pull `p`, the angle (radians) between its outward
/// normals and `p`. Every normal of a cone makes the same angle with its axis, so one exact
/// normal on the face gives it for the whole face: under a quarter turn by the cone's draft
/// when it leans away from the parting plane, over when it leans back. The kernel's proved
/// range is taken over a ball round the whole face and reaches past that one value, so a cone
/// drafted by exactly the angle before looked short of it and was drafted again. `None` for
/// any other face, or where the kernel can't give a normal.
fn cone_lean(b: &kernel::Body, k: usize, p: Vec3) -> Option<f64> {
    let Some(FaceSurface::Cone { apex, axis, .. }) = kernel::face_surface(b, k) else { return None };
    if Vec3::from(axis).cross(p).len() >= SQUARE {
        return None;
    }
    let (_, normal) = normal_near(b, k, apex)?;
    Some(normal.dot(p).clamp(-1.0, 1.0).acos())
}

/// Whether face `k` of `b` is a hole or an inside round whose axis runs across the pull `p`:
/// a cylinder across `p` whose outward normal, at an exact point of the face, points toward
/// its axis (the material is outside it).
fn hole_across(b: &kernel::Body, k: usize, p: Vec3) -> bool {
    let Some(FaceSurface::Cylinder { origin, axis, .. }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.dot(p).abs() >= SQUARE {
        return false;
    }
    let Some((at, normal)) = normal_near(b, k, origin) else { return false };
    let off = at - origin;
    let out = off - axis * off.dot(axis);
    normal.dot(out) < 0.0
}

/// Whether face `k` of `b` is an outside cylinder across the pull `p` (a boss, a lug) with part
/// of it facing straight back toward the parting plane: the point of its surface whose normal is
/// `-p`, at the station of a point on the face, lies on the face (from exact surfaces). That part
/// has sand between it and the parting plane, an undercut; the kernel's bound on a whole round's
/// normals is often not proved, so this is read from one exact point.
fn faces_back(b: &kernel::Body, k: usize, p: Vec3) -> bool {
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.dot(p).abs() >= SQUARE {
        return false;
    }
    let Some((at, normal)) = normal_near(b, k, origin) else { return false };
    let off = at - origin;
    let out = off - axis * off.dot(axis);
    if normal.dot(out) <= 0.0 {
        return false;
    }
    let across = p - axis * p.dot(axis);
    let len = across.len();
    if len <= 0.0 {
        return false;
    }
    let back = origin + axis * off.dot(axis) - across * (radius / len);
    let Some((on, n)) = normal_near(b, k, back) else { return false };
    (on - back).len() < 1e-7 * radius.max(1.0) && n.dot(p) < 0.0
}

/// Whether face `k` of `b` is a round across the pull `p` whose normals run only between those of
/// planes that already have the angle's draft: a cylinder whose axis is square to `p`, tangent
/// to at least two planes of `b` that have the draft (from exact surfaces). `hi` is the kernel's
/// proved bound on its normals' angle to `p`, `None` when it has none (a round held as a blend).
///
/// The kernel's bound for a cylinder is taken over a ball round the whole face, so it reaches
/// past the face's own normals: a round that followed a drafted wall, which meets that wall at
/// exactly the angle, is bounded just over it. Its normals sweep the arc between the planes'
/// normals at its tangent lines, both within a quarter turn less the angle of `p`. The short
/// arc between them stays within that; the long one passes the far side of `p`, past a quarter
/// turn. So the round has the draft when its bound shows no normal past a quarter turn, or, for
/// a blend, whose section never turns a half turn, always.
fn rides_drafted_planes(b: &kernel::Body, k: usize, p: Vec3, angle: f64, hi: Option<f64>) -> bool {
    if hi.is_some_and(|hi| hi > std::f64::consts::FRAC_PI_2 + UNDERCUT_SLACK) {
        return false;
    }
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    if axis.dot(p).abs() >= SQUARE {
        return false;
    }
    let tangent = (0..b.face_count())
        .filter(|&j| j != k)
        .filter(|&j| match kernel::face_surface(b, j) {
            Some(FaceSurface::Plane { normal, point }) => {
                let normal = Vec3::from(normal);
                normal.dot(axis).abs() < SQUARE && ((origin - point).dot(normal).abs() - radius).abs() < 1e-7 * radius.max(1.0)
            }
            _ => false,
        })
        .filter(|&j| has_draft(b, j, p, angle))
        .count();
    tangent >= 2
}

/// The faces of one side `b` (pulled along `side` × `n`) that can't be drafted, with why: those
/// whose surface is neither drafted nor left alone, unless they already have the angle's draft
/// everywhere (a tapered plane, a cone, a dome).
fn refused_on_side(
    b: &kernel::Body,
    n: Vec3,
    side: f64,
    plane: &Plane,
    on_plane: f64,
    angle: f64,
    kept: &BTreeSet<usize>,
) -> Result<Vec<(usize, Why)>> {
    let p = n * side;
    let mut out = Vec::new();
    // Keep undrafted: a kept face tangent to a wall that is drafted can't stay as drawn (the
    // draft rebuilds or loses the tangent edge): refused. Kept faces are otherwise left out.
    for &k in kept {
        if tangent_to_a_drafted_wall(b, k, n, plane, on_plane, kept) {
            out.push((k, Why::KeptTangent));
        }
    }
    // A wall cone about the pull drafted before: kept when it has the angle (see `has_draft`),
    // refused when it leans back or leans away by less.
    for k in faces_with(b, n, plane, on_plane, Role::Wall).into_iter().filter(|k| !kept.contains(k)) {
        match cone_lean(b, k, p) {
            Some(lean) if lean > std::f64::consts::FRAC_PI_2 + UNDERCUT_SLACK => out.push((k, Why::Undercut)),
            Some(lean) if lean > std::f64::consts::FRAC_PI_2 - angle + DRAFT_SLACK => out.push((k, Why::DraftedLess)),
            _ => {}
        }
    }
    // A ring left alone (natural draft) that a drafted plane is tangent to can't stay put while
    // that plane tilts, and can't follow it (the round between a cylinder and a tilted plane is
    // no longer a ring): a boss's top round parted through its axis (Leo's G-2).
    for k in faces_with(b, n, plane, on_plane, Role::NaturalDraft).into_iter().filter(|k| !kept.contains(k)) {
        let Some(FaceSurface::Torus { center, axis, minor, .. }) = kernel::face_surface(b, k) else { continue };
        let axis = Vec3::from(axis);
        let beside_a_wall = faces_with(b, n, plane, on_plane, Role::Wall).into_iter().any(|j| match kernel::face_surface(b, j) {
            Some(FaceSurface::Plane { normal, point }) => {
                Vec3::from(normal).cross(axis).len() < SQUARE && ((point - center).dot(axis).abs() - minor).abs() < 1e-7 * minor.max(1.0)
            }
            _ => false,
        });
        if beside_a_wall {
            out.push((k, Why::TooLittle));
        }
    }
    // A face square to the pull that faces back at the plane over material: an undercut.
    for k in faces_with(b, n, plane, on_plane, Role::Leave).into_iter().filter(|k| !kept.contains(k)) {
        if overhang(b, k, p, plane, on_plane) {
            out.push((k, Why::Undercut));
        }
    }
    for k in faces_with(b, n, plane, on_plane, Role::Refuse).into_iter().filter(|k| !kept.contains(k)) {
        // A round that follows the walls: a full-round end, or a corner round beside one wall,
        // whether the design drew it or a fillet added it (user, 2026-12-03).
        #[cfg(feature = "full_round_follow")]
        if full_round_end(b, k, n, plane, on_plane) || boss_round(b, k, n, plane, on_plane) {
            continue;
        }
        let why = match normal_range(b, k, p)? {
            Some([_, hi]) if hi <= std::f64::consts::FRAC_PI_2 - angle + DRAFT_SLACK => continue,
            Some([_, hi]) if rides_drafted_planes(b, k, p, angle, Some(hi)) => continue,
            None if rides_drafted_planes(b, k, p, angle, None) => continue,
            // A round riding planes that lean away, but by less than the angle (a full-round end
            // that followed an earlier, smaller draft): already tilted, not a round to add after.
            Some([_, hi]) if rides_drafted_planes(b, k, p, LEANS_AWAY, Some(hi)) => Why::DraftedLess,
            None if rides_drafted_planes(b, k, p, LEANS_AWAY, None) => Why::DraftedLess,
            _ if nearly_square(b, k, p) => Why::NearlySquare,
            _ if hole_across(b, k, p) => Why::HoleAcross,
            _ if faces_back(b, k, p) => Why::Undercut,
            Some([_, hi]) if hi > std::f64::consts::FRAC_PI_2 + UNDERCUT_SLACK => Why::Undercut,
            Some(_) if matches!(kernel::face_surface(b, k), Some(FaceSurface::Plane { .. })) => Why::DraftedLess,
            Some(_) => Why::TooLittle,
            // A round held as a blend has no bounded normals, but it meets its wall
            // tangentially: no draft there.
            None if matches!(kernel::face_surface(b, k), Some(FaceSurface::Cylinder { .. } | FaceSurface::Torus { .. })) => Why::TooLittle,
            None => Why::Unproved,
        };
        out.push((k, why));
    }
    Ok(out)
}

/// A face name cut short at its first nested part (`F16:blend(F6:…` → `F16:blend…`).
fn short_name(name: &str) -> String {
    match name.find(['(', '#']) {
        Some(i) => format!("{}…", &name[..i]),
        None => name.to_string(),
    }
}

/// An angle in degrees, without trailing zeros.
fn degrees(a: f64) -> String {
    let d = format!("{:.3}", a.to_degrees());
    let d = d.trim_end_matches('0').trim_end_matches('.');
    format!("{d}°")
}

/// Whether face `k` of `b` is shaped as a full-round end: a cylinder tangent to two planes on
/// opposite sides of it (from exact surfaces), not a corner round between two faces at an angle.
fn full_round_shape(b: &kernel::Body, k: usize) -> bool {
    let Some(FaceSurface::Cylinder { origin, axis, radius }) = kernel::face_surface(b, k) else { return false };
    let axis = Vec3::from(axis);
    let normals: Vec<Vec3> = (0..b.face_count())
        .filter(|&j| j != k)
        .filter_map(|j| match kernel::face_surface(b, j) {
            Some(FaceSurface::Plane { normal, point }) => {
                let normal = Vec3::from(normal);
                (normal.dot(axis).abs() < SQUARE && ((origin - point).dot(normal).abs() - radius).abs() < 1e-7 * radius.max(1.0)).then_some(normal)
            }
            _ => None,
        })
        .collect();
    normals.iter().enumerate().any(|(i, a)| normals.iter().skip(i + 1).any(|b| a.dot(*b) < -1.0 + SQUARE))
}

/// The refusal for faces `refused` of `mb` (faces of the body before the feature), grouped by
/// why and by the feature that made them, with a few short names and what to do.
fn refusal_message(doc: &Document, mb: &ModelBody, refused: &[(usize, Why)], angle: f64, this: u64) -> String {
    let names = crate::naming::face_names(mb);
    // The feature that made a face, and whether it is the one that made the body: drafting
    // before that one can't be done, so its faces get other advice.
    let feature_of = |name: &str| -> Option<(String, bool)> {
        let id: u64 = name.strip_prefix('F')?.split(|c: char| !c.is_ascii_digit()).next()?.parse().ok()?;
        doc.features.iter().find(|f| f.id == id).map(|f| (f.name.clone(), id == mb.feature))
    };
    let deg = degrees(angle);
    let mut parts = Vec::new();
    for why in [Why::Undercut, Why::KeptTangent, Why::HoleAcross, Why::DraftedLess, Why::NearlySquare, Why::TooLittle, Why::Unproved] {
        let faces: Vec<String> =
            refused.iter().filter(|(_, w)| *w == why).map(|&(k, _)| names.get(k).cloned().unwrap_or_else(|| format!("face {k}"))).collect();
        if faces.is_empty() {
            continue;
        }
        // by feature, in timeline order of first appearance
        let mut by_feature: Vec<(String, usize, bool)> = Vec::new();
        for f in &faces {
            let (feat, made_body) = feature_of(f).unwrap_or_else(|| ("an earlier feature".to_string(), false));
            match by_feature.iter_mut().find(|(n, ..)| *n == feat) {
                Some((_, c, _)) => *c += 1,
                None => by_feature.push((feat, 1, made_body)),
            }
        }
        let from = by_feature.iter().map(|(f, c, _)| format!("{c} from {f}")).collect::<Vec<_>>().join(", ");
        let shown = faces.iter().take(3).map(|f| short_name(f)).collect::<Vec<_>>().join(", ");
        let more = if faces.len() > 3 { ", …" } else { "" };
        // The features a draft could go before, and the one that made the body (if it made any).
        let later = by_feature.iter().filter(|(.., made)| !made).map(|(f, ..)| f.as_str()).collect::<Vec<_>>().join(", ");
        let maker = by_feature.iter().find(|(.., made)| *made).map(|(f, ..)| f.as_str());
        let before = if later.is_empty() { String::new() } else { format!(" (draft before {later}, or suppress, draft, then add them)") };
        let one = faces.len() == 1;
        // the full-round tip only where a face is shaped as one
        let full_round = refused.iter().any(|&(k, w)| w == why && full_round_shape(&mb.body, k));
        let tip = if full_round { "; a full-round end can be modeled square, drafted, then rounded" } else { "" };
        // "suppress that draft" only where the design has an earlier draft to suppress
        let drafted_before =
            doc.features.iter().any(|f| f.id != this && matches!(f.kind, crate::FeatureKind::Draft { .. } | crate::FeatureKind::PartingDraft { .. }));
        let (what, advice) = match why {
            Why::Undercut => (
                if one { "leans back toward the parting plane (an undercut)" } else { "lean back toward the parting plane (undercuts)" },
                "core them, add them after the draft (holes across the pull are drilled), or move the parting plane".to_string(),
            ),
            Why::HoleAcross => (
                if one { "is a hole or inside round across the pull" } else { "are holes or inside rounds across the pull" },
                match maker {
                    None => format!("holes across the pull are drilled, and inside rounds added, after the draft{before}"),
                    Some(m) if later.is_empty() => {
                        format!("holes across the pull are drilled after the draft: {m} made the body, so take them out of it and add them after")
                    }
                    Some(m) => format!(
                        "holes across the pull are drilled, and inside rounds added, after the draft{before}; those from {m}, which made the body, come out of it and go after"
                    ),
                },
            ),
            Why::DraftedLess => (
                if one { "already leans away, but by less than the angle" } else { "already lean away, but by less than the angle" },
                if drafted_before {
                    format!(
                        "drafting a face that's already tilted isn't supported yet: give it at least {deg} where it's made (an earlier draft, or its sketch), or suppress that draft and draft here"
                    )
                } else {
                    format!("drafting a face that's already tilted isn't supported yet: give it at least {deg} where it's made (its sketch)")
                },
            ),
            Why::TooLittle => (
                if one {
                    "has less than the draft angle and can't follow the drafted walls yet"
                } else {
                    "have less than the draft angle and can't follow the drafted walls yet"
                },
                match maker {
                    None => format!("rounds go after the draft{before}{tip}"),
                    Some(m) if later.is_empty() => {
                        format!("{m} made the body, so draw those corners square there and round them with a fillet after the draft")
                    }
                    Some(m) => format!(
                        "rounds go after the draft{before}; those from {m}, which made the body, can be drawn square there and rounded with a fillet after the draft"
                    ),
                },
            ),
            Why::KeptTangent => (
                if one {
                    "is kept undrafted but is tangent to a drafted wall, so it can't stay as drawn"
                } else {
                    "are kept undrafted but are tangent to a drafted wall, so they can't stay as drawn"
                },
                "take them out of Keep undrafted, or keep the walls they touch too".to_string(),
            ),
            Why::NearlySquare => (
                if one {
                    "is within 0.01° of square to the pull, but not exactly"
                } else {
                    "are within 0.01° of square to the pull, but not exactly"
                },
                "the draft takes walls exactly along the pull: square them up where they're made (their sketch)".to_string(),
            ),
            Why::Unproved => ("can't be checked for draft", "draft the faces by hand".to_string()),
        };
        parts.push(format!("{} {what} ({from}: {shown}{more}): {advice}", faces.len()));
    }
    let total = refused.len();
    let head = if total == 1 { format!("can't draft one face at {deg}") } else { format!("can't draft {total} faces at {deg}") };
    format!("{head}: {}", parts.join("; "))
}

/// What Parting Draft did with each face of its body (the body before the feature), by face
/// name, from its last build: the reply lists them so a script or an agent sees what the tool
/// did without comparing face lists. A face the plane cut is listed once, under what it had done
/// on either side, in this order of precedence.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct PartingDraftReport {
    /// Faces kept exactly as drawn (Keep undrafted).
    pub kept: Vec<String>,
    /// Walls tilted by the angle.
    pub drafted: Vec<String>,
    /// (POC, `full_round_follow`) Full-round ends that moved with their drafted walls.
    pub followed: Vec<String>,
    /// Faces that already had the angle's draft, kept as they were: tapered planes, cones
    /// drafted before, domes, and rounds riding drafted planes.
    pub kept_taper: Vec<String>,
    /// Rounds cut through their axis by the parting plane, which have natural draft.
    pub natural_draft: Vec<String>,
    /// Planes across the pull (tops, bottoms, faces in the parting plane), left as they were.
    pub left_alone: Vec<String>,
}

/// What the draft does with a face, by precedence (see [`PartingDraftReport`]).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
enum Done {
    Kept,
    Drafted,
    Followed,
    KeptTaper,
    NaturalDraft,
    LeftAlone,
}

/// Whether face `k` is a full-round end that follows the walls (always false without the POC).
fn follows(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64) -> bool {
    #[cfg(feature = "full_round_follow")]
    return full_round_end(b, k, n, plane, on_plane) || boss_round(b, k, n, plane, on_plane);
    #[cfg(not(feature = "full_round_follow"))]
    {
        let _ = (b, k, n, plane, on_plane);
        false
    }
}

/// What the draft does with each face of `b`, one side (`side` +1 or −1 along `n`) that has
/// passed [`refused_on_side`]: walls are drafted unless they already have the draft, and every
/// face left over already has it (kept with its taper).
fn done_on_side(b: &kernel::Body, n: Vec3, side: f64, plane: &Plane, on_plane: f64, angle: f64, kept: &BTreeSet<usize>) -> Vec<(usize, Done)> {
    (0..b.face_count())
        .map(|k| {
            let done = match face_role(b, k, n, plane, on_plane) {
                _ if kept.contains(&k) => Done::Kept,
                Role::Wall if has_draft(b, k, n * side, angle) => Done::KeptTaper,
                Role::Wall => Done::Drafted,
                Role::NaturalDraft => Done::NaturalDraft,
                Role::Leave => Done::LeftAlone,
                Role::Refuse if follows(b, k, n, plane, on_plane) => Done::Followed,
                // past the refusals: it already has the angle's draft (a tapered plane, a dome,
                // a round riding drafted planes)
                Role::Refuse => Done::KeptTaper,
            };
            (k, done)
        })
        .collect()
}

/// The faces kept with their taper in `done` (faces of `mb`), for naming in a refusal: a few
/// short names and the features that made them ("F4:side:l2 from LongWalls").
fn kept_names(doc: &Document, mb: &ModelBody, done: &BTreeMap<usize, Done>) -> String {
    let names = crate::naming::face_names(mb);
    let kept: Vec<&String> = done.iter().filter(|(_, d)| **d == Done::KeptTaper).filter_map(|(&k, _)| names.get(k)).collect();
    let shown: Vec<String> = kept.iter().take(3).map(|n| short_name(n)).collect();
    let mut features: Vec<String> = Vec::new();
    for n in &kept {
        let id: Option<u64> = n.strip_prefix('F').and_then(|r| r.split(|c: char| !c.is_ascii_digit()).next()).and_then(|d| d.parse().ok());
        if let Some(f) = id.and_then(|id| doc.features.iter().find(|f| f.id == id)) {
            if !features.contains(&f.name) {
                features.push(f.name.clone());
            }
        }
    }
    let more = if kept.len() > 3 { ", …" } else { "" };
    if shown.is_empty() {
        String::new()
    } else if features.is_empty() {
        format!("{}{more}", shown.join(", "))
    } else {
        format!("{}{more} from {}", shown.join(", "), features.join(", "))
    }
}

/// The report for faces `done` of `mb` (faces of the body before the feature).
fn report(mb: &ModelBody, done: &BTreeMap<usize, Done>) -> PartingDraftReport {
    let names = crate::naming::face_names(mb);
    let mut r = PartingDraftReport::default();
    for (&k, &d) in done {
        let name = names.get(k).cloned().unwrap_or_else(|| format!("face {k}"));
        match d {
            Done::Kept => r.kept.push(name),
            Done::Drafted => r.drafted.push(name),
            Done::Followed => r.followed.push(name),
            Done::KeptTaper => r.kept_taper.push(name),
            Done::NaturalDraft => r.natural_draft.push(name),
            Done::LeftAlone => r.left_alone.push(name),
        }
    }
    r
}

/// The faces of `b` with role `want`, by number.
fn faces_with(b: &kernel::Body, n: Vec3, plane: &Plane, on_plane: f64, want: Role) -> Vec<usize> {
    (0..b.face_count()).filter(|&k| face_role(b, k, n, plane, on_plane) == want).collect()
}

/// Face `k`'s role: [`role`] by its analytic surface, and (POC, `full_round_follow`) a spline face
/// the kernel's draft takes as a wall swept straight along the pull (an extruded spline side) is
/// a wall too.
fn face_role(b: &kernel::Body, k: usize, n: Vec3, plane: &Plane, on_plane: f64) -> Role {
    let surface = kernel::face_surface(b, k);
    let r = role(surface, n, plane, on_plane);
    #[cfg(feature = "full_round_follow")]
    if r == Role::Refuse && surface.is_none() && b.face_drafts_as_swept_wall(k, n) {
        return Role::Wall;
    }
    r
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

/// The kernel's refusal to draft `which`, in the user's words where we know the cause: with
/// Shrink, a wall that closes to nothing is an angle too steep for the body; a result that fails
/// its check is that or the kernel's draft about the parting plane failing, so both are named.
fn refusal(e: kernel::KernelError, method: PartingMethod, which: &str, rounds: &str, kept: &str, meeting: &str) -> DocError {
    // Only the symptom of a wall narrowed to nothing: the result fails a check its input passed.
    // Any other refusal is the kernel's own, passed on as it is.
    let why = e.to_string();
    // A round that ends against another face (a rim round stopped by a lug: a mitred corner)
    // can't be taken off with its neighbor to follow the drafted walls (Leo's K-4).
    if why.contains("mitred blends") {
        let named = if rounds.is_empty() { String::new() } else { format!(" ({rounds})") };
        return DocError::Invalid(format!(
            "can't draft {which}: rounds{named} end against other faces at a mitred corner, and rounds like that can't follow a drafted wall yet: add them after the draft (suppress them, draft, then add them back)"
        ));
    }
    // A chain of rounds that other faces cut (a round along the top edge of a rounded outline,
    // its straight and corner pieces meeting) can't be taken off to follow either (Leo's K-6).
    if why.contains("cut by other faces could not be taken off") {
        let named = if rounds.is_empty() { String::new() } else { format!(" ({rounds})") };
        return DocError::Invalid(format!(
            "can't draft {which}: rounds{named} run into other rounds or faces along the drafted walls, and rounds like that can't follow a drafted wall yet: add them after the draft (suppress them, draft, then add them back)"
        ));
    }
    // Any of the kernel's refusals with Shrink (the error's kind has changed between kernel
    // versions; the words are what tell the cause).
    let shrink_refused = method == PartingMethod::Shrink;
    if shrink_refused && why.contains("closes to nothing") {
        return DocError::Invalid(format!(
            "can't draft {which} at this angle with Shrink: a wall narrows to nothing before its far end. Use a smaller angle, or Enlarge"
        ));
    }
    // A result that fails its check has two causes the kernel's words don't tell apart: a wall
    // that narrowed to nothing (a steep angle on a tall body), or the draft about a neutral plane
    // at the parting line failing (Model A at Boss: Enlarge's neutral plane at the far end builds
    // the same walls). Name both, with what to try for each.
    if shrink_refused && why.contains("fails its check") {
        return DocError::Invalid(format!(
            "can't draft {which} with Shrink: either a wall narrows to nothing before its far end (use a smaller angle), or the kernel can't draft these walls about the parting plane (Enlarge drafts them about the far end and may build)"
        ));
    }
    // Enlarge grows every wall to the outline at the taller side's far end, so a short feature's
    // walls grow by the whole body's height × tan(angle): beside a taller wall, the two can run
    // into each other (Leo's gearbox cover: a 5 mm boss 0.7 mm from the housing).
    // Enlarge moves every wall; where the kernel can't close the moved walls' loops (A1 on YZ,
    // an arc kept with its taper beside walls Enlarge grows), Shrink, which moves them less near
    // the parting line, has built: say so rather than pass the trace on.
    // A drafted face Enlarge grows past a face kept where it is (a wall tapered in its sketch,
    // flush with a drafted edge below it) would need a new ledge the kernel doesn't make
    // (Leo's K-7); Shrink, which doesn't grow the parting line, builds.
    // (the kernel's words: "the edge would vanish", later "an edge of its offset closes to nothing")
    if method == PartingMethod::Enlarge && (why.contains("the edge would vanish") || (why.contains("closes to nothing") && !kept.is_empty())) {
        let beside =
            if kept.is_empty() { "a face kept as it is beside it".to_string() } else { format!("a face kept with its taper beside it ({kept})") };
        return DocError::Invalid(format!(
            "can't draft {which} with Enlarge: a drafted face would grow past {beside}, which needs a ledge the draft doesn't make. Try Shrink, or set the tapered wall back from the edge"
        ));
    }
    if method == PartingMethod::Enlarge
        && (why.contains("gap in its offset's loops") || why.contains("is not a manifold solid") || why.contains("closes to nothing"))
    {
        return DocError::Invalid(format!(
            "can't draft {which} with Enlarge: the kernel can't close the drafted walls around the faces kept beside them. Try Shrink"
        ));
    }
    if method == PartingMethod::Enlarge && (why.contains("loops cross") || why.contains("crossing_loops")) {
        return DocError::Invalid(format!(
            "can't draft {which} with Enlarge: grown walls run into each other. Enlarge grows every wall by the taller side's height × tan(angle), so a short feature close to a taller wall (a boss beside a housing) can meet it. Use Shrink, or leave more room between them"
        ));
    }
    // Rounds that follow the walls and meet each other (two root rounds at a gusset's corner):
    // the kernel can't move both where they cross (Leo's K-2). Named when the kernel refuses.
    if !meeting.is_empty() {
        return DocError::Invalid(format!(
            "can't draft {which}: the rounds {meeting} meet each other, and rounds that meet can't follow the drafted walls together yet: add one of them after the draft (suppress it, draft, then add it back)"
        ));
    }
    DocError::Kernel(e)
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
    exclude: &[Vec3],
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
    // Keep undrafted: the faces picked, as faces of the body before the feature.
    let pick_tol = (mb.body.size() * 1e-4).max(1e-4);
    let mut kept_input: BTreeSet<usize> = BTreeSet::new();
    for &at in exclude {
        let k = mb
            .body
            .face_at(at, pick_tol)
            .ok_or_else(|| DocError::Invalid(format!("Keep undrafted: no face of the body at [{:.3}, {:.3}, {:.3}]", at.x, at.y, at.z)))?;
        kept_input.insert(k);
    }
    // The kept faces of a side cut from it (faces from a kept face of the body).
    let kept_on = |piece: &Traced| -> BTreeSet<usize> {
        (0..piece.body.face_count()).filter(|&k| from_face(piece.body.history(), k, 0).is_some_and(|f| kept_input.contains(&f))).collect()
    };

    // Faces are refused side by side, after the cut ([`refused_on_side`]): a face's draft
    // depends on the side it is on.
    if faces_with(&mb.body, n, &pl, on_plane, Role::Wall).is_empty() {
        // A body drafted before has no planes left along the normal: say so rather than that
        // it has nothing that could be drafted.
        let leaning = !faces_with(&mb.body, n, &pl, on_plane, Role::Refuse).is_empty();
        return Err(DocError::Invalid(if leaning {
            "the body has no walls left to draft: its sides already lean away from the parting plane (drafted before?), and no planes along its normal or cylinders or cones around it remain".into()
        } else {
            "the body has no walls to draft: no planes along the parting plane's normal, and no cylinders or cones around it".into()
        }));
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
    // Rounds that follow the walls and touch another round on a surface of its own (not the
    // pieces of one round): another follower, or a fillet's round drafted as a wall. Named if
    // the kernel then refuses (Leo's K-2: a base root round meeting a wall root round).
    let meeting = {
        let names = crate::naming::face_names(&mb);
        let follower = |k: usize| face_role(&mb.body, k, n, &pl, on_plane) == Role::Refuse && follows(&mb.body, k, n, &pl, on_plane);
        let mut pairs: Vec<String> = Vec::new();
        for k in (0..mb.body.face_count()).filter(|&k| follower(k)) {
            // another round it touches: one that follows too, or a fillet's round drafted as a wall
            let round = |j: usize| follower(j) || names.get(j).is_some_and(|n| n.contains("blend("));
            for j in kernel::face_neighbours(&mb.body, k).into_iter().filter(|&j| j != k && round(j) && (j > k || !follower(j))) {
                if kernel::face_surface(&mb.body, k) != kernel::face_surface(&mb.body, j) {
                    let name = |f: usize| names.get(f).map(|n| short_name(n)).unwrap_or_else(|| format!("face {f}"));
                    pairs.push(format!("{} and {}", name(k), name(j)));
                }
            }
        }
        pairs.truncate(2);
        pairs.join("; ")
    };
    // The rounds a fillet added, for naming in a refusal: a few short names and the features
    // that made them ("F3:blend…, F3:blend… from RimRound").
    let rounds = {
        let names = crate::naming::face_names(&mb);
        let all: Vec<&String> = (0..mb.body.face_count()).filter_map(|k| names.get(k)).filter(|n| n.contains("blend(")).collect();
        let shown: Vec<String> = all.iter().take(3).map(|n| short_name(n)).collect();
        let mut features: Vec<String> = Vec::new();
        for n in &all {
            let id: Option<u64> = n.strip_prefix('F').and_then(|r| r.split(|c: char| !c.is_ascii_digit()).next()).and_then(|d| d.parse().ok());
            if let Some(f) = id.and_then(|id| doc.features.iter().find(|f| f.id == id)) {
                if !features.contains(&f.name) {
                    features.push(f.name.clone());
                }
            }
        }
        let more = if all.len() > 3 { ", …" } else { "" };
        if features.is_empty() { format!("{}{more}", shown.join(", ")) } else { format!("{}{more} from {}", shown.join(", "), features.join(", ")) }
    };
    let draft_side = |cut: Traced, side: f64, which: &str, kept: &str, keep: &BTreeSet<usize>| -> Result<Side> {
        let mut walls = faces_with(&cut.body, n, &pl, on_plane, Role::Wall);
        // Keep undrafted: those faces stay as drawn.
        walls.retain(|k| !keep.contains(k));
        // A cone about the pull that already leans away by the angle keeps its taper.
        walls.retain(|&k| !has_draft(&cut.body, k, n * side, a));
        if walls.is_empty() {
            return Ok(Side { drafted: cut.clone(), cut, did_draft: false });
        }
        let drafted =
            kernel::draft_faces(&cut.body, &walls, &neutral(side), n * side, a).map_err(|e| refusal(e, method, which, &rounds, kept, &meeting))?;
        Ok(Side { drafted: Traced::step(drafted, &[&cut]), cut, did_draft: true })
    };
    let input = mb.traced();

    // A flat-back pattern: the plane lies on a face; the whole body is drafted away from it.
    if lo >= -on_plane || hi <= on_plane {
        let side = if hi > on_plane { 1.0 } else { -1.0 };
        let refused = refused_on_side(&input.body, n, side, &pl, on_plane, a, &kept_input)?;
        if !refused.is_empty() {
            return Err(DocError::Invalid(refusal_message(doc, &mb, &refused, a, f.id)));
        }
        let done: BTreeMap<usize, Done> = done_on_side(&input.body, n, side, &pl, on_plane, a, &kept_input).into_iter().collect();
        let faces = report(&mb, &done);
        // Nothing is cut, so every wall keeps its name.
        let kept = kept_names(doc, &mb, &done);
        let made = draft_side(input, side, "the walls", &kept, &kept_input)?;
        st.parting_drafts.insert(f.id, faces);
        if let Some(slot) = st.bodies.get_mut(i) {
            *slot = mb.remade(made.drafted);
        }
        return Ok(());
    }

    let cut = |positive: bool| -> Result<Traced> {
        half(&input, &pl, positive)?.ok_or_else(|| DocError::Invalid("the parting plane left nothing on one side".into()))
    };
    // The two cuts are independent too: made at the same time.
    let mut cuts = kernel::map_on_threads(&[true, false], 2, |positive| cut(*positive)).into_iter();
    let mut next_cut = || cuts.next().flatten().unwrap_or_else(|| Err(DocError::Invalid("cutting the body at the parting plane failed".into())));
    let (pos_cut, neg_cut) = (next_cut()?, next_cut()?);
    // Each side's refusals, as faces of the body before the feature (a face the plane cuts is
    // named once, the worse of its two sides).
    let mut refused: BTreeMap<usize, Why> = BTreeMap::new();
    for (piece, side) in [(&pos_cut, 1.0), (&neg_cut, -1.0)] {
        for (k, why) in refused_on_side(&piece.body, n, side, &pl, on_plane, a, &kept_on(piece))? {
            let face = from_face(piece.body.history(), k, 0).unwrap_or(k);
            let worst = refused.get(&face).map_or(why, |&w| w.min(why));
            refused.insert(face, worst);
        }
    }
    if !refused.is_empty() {
        let refused: Vec<(usize, Why)> = refused.into_iter().collect();
        return Err(DocError::Invalid(refusal_message(doc, &mb, &refused, a, f.id)));
    }
    // What is done with each face, as faces of the body before the feature (the faces the cut
    // made, in the parting plane, are left out: they are no face of that body).
    let mut done: BTreeMap<usize, Done> = BTreeMap::new();
    for (piece, side) in [(&pos_cut, 1.0), (&neg_cut, -1.0)] {
        for (k, d) in done_on_side(&piece.body, n, side, &pl, on_plane, a, &kept_on(piece)) {
            if let Some(face) = from_face(piece.body.history(), k, 0) {
                let first = done.get(&face).map_or(d, |&e| e.min(d));
                done.insert(face, first);
            }
        }
    }
    st.parting_drafts.insert(f.id, report(&mb, &done));
    let kept = kept_names(doc, &mb, &done);
    let (pos_keep, neg_keep) = (kept_on(&pos_cut), kept_on(&neg_cut));
    // The two sides are independent: drafted at the same time (one after the other in the
    // browser build), as the kernel's draft is most of the feature's time.
    let jobs = [(pos_cut, 1.0, "the walls on the pos side", pos_keep), (neg_cut, -1.0, "the walls on the neg side", neg_keep)];
    let mut sides = kernel::map_on_threads(&jobs, 2, |(cut, side, which, keep)| draft_side(cut.clone(), *side, which, &kept, keep)).into_iter();
    let mut next_side = || sides.next().flatten().unwrap_or_else(|| Err(DocError::Invalid("drafting one side of the parting plane failed".into())));
    let pos = next_side()?;
    let neg = next_side()?;
    // The faces the plane cuts: those with a piece on each side. Only their pieces get side tags
    // (`#[F<n>:split:pos]`); a wall on one side is only tilted and keeps its name.
    let crossing: BTreeSet<usize> = pos.input_faces().intersection(&neg.input_faces()).copied().collect();

    if split {
        let named = |k: usize, fallback: String| -> String { f.body_names.get(k).filter(|n| !n.trim().is_empty()).cloned().unwrap_or(fallback) };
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
        // Faces left alone at the parting line (natural draft) don't move, while the walls they
        // meet on the other side do: name them, and what to try.
        let names = crate::naming::face_names(&mb);
        let still: Vec<String> = done
            .iter()
            .filter(|(_, d)| **d == Done::NaturalDraft)
            .map(|(&k, _)| short_name(&names.get(k).cloned().unwrap_or_else(|| format!("face {k}"))))
            .collect();
        let at = if still.is_empty() {
            String::new()
        } else {
            format!(", where {} (left alone: axis in the parting plane) meets a wall drafted on the other side", still.join(", "))
        };
        let try_this = match method {
            PartingMethod::Enlarge => "Try Shrink, which keeps the walls' size at the parting line, or move the parting plane",
            PartingMethod::Shrink => "Move the parting plane",
        };
        return Err(DocError::Invalid(format!(
            "the two sides don't meet on the same outline at the parting line: the draft would leave a step{at}. {try_this}"
        )));
    }
    if let Some(slot) = st.bodies.get_mut(i) {
        *slot = mb.remade(joined);
    }
    // (POC pictures) with SOLIDCRAFT_PD_DEBUG_DIR set, the hidden steps stay as extra bodies.
    #[cfg(feature = "full_round_follow")]
    if std::env::var_os("SOLIDCRAFT_PD_DEBUG_DIR").is_some() {
        for (name, step) in
            [("PD 1 pos cut", &pos.cut), ("PD 1 neg cut", &neg.cut), ("PD 2 pos drafted", &pos.drafted), ("PD 2 neg drafted", &neg.drafted)]
        {
            st.bodies.push(ModelBody::traced_new(name.to_string(), step.clone(), f.id));
        }
    }
    Ok(())
}
