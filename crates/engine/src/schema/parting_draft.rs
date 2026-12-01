//! Contract and result type for `solid.parting_draft` (`cmd/parting_draft.rs`), a prototype.
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

use super::types::{AngleExpr, FeatureCommon, PlaneParam, feature_common};

/// Where the walls keep their size.
#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PartingDraftKeep {
    /// At the far ends: the draft adds material.
    Ends,
    /// At the parting line: the draft removes material.
    PartingLine,
}

/// Draft every wall of a body away from a parting plane, on both sides, with no face picking.
/// A prototype: it adds a Split Body, a Draft for each side and a Combine.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PartingDraftParams {
    /// The parting plane. Each side is pulled away from it, along its normal.
    pub plane: PlaneParam,
    /// The draft angle, more than 0 deg and less than 45 deg.
    pub angle: AngleExpr,
    /// Where the walls keep their size. Default: ends.
    #[serde(default)]
    pub keep: Option<PartingDraftKeep>,
    /// The body to draft, by name. Default: the only body.
    #[serde(default)]
    pub body: Option<String>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}

/// What `solid.parting_draft` returns.
#[derive(Debug, Serialize, JsonSchema)]
pub struct PartingDraftResult {
    /// The body drafted.
    pub body: String,
    /// Every body after the draft.
    pub bodies: Vec<String>,
    /// 2 when the plane crosses the body, 1 when the body is on one side of it.
    pub sides: usize,
    /// How many of the body's faces are walls.
    pub walls: usize,
    /// How many faces were drafted, counting a wall the plane crosses once on each side.
    pub drafted_faces: usize,
    /// The round faces left alone because their axis lies in the plane (natural draft).
    pub natural_draft: Vec<String>,
    /// Where the walls kept their size: ends or parting_line.
    pub keep: String,
}
