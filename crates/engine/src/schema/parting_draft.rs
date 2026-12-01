//! Contract for `solid.parting_draft` (`cmd/parting_draft.rs`). It replies with the plain feature
//! reply, [`super::features::FeatureResult`].
use schemars::JsonSchema;
use serde::Deserialize;

use super::types::{AngleExpr, FeatureCommon, PlaneParam, feature_common};

/// How the walls are drafted.
#[derive(Clone, Copy, Debug, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PartingDraftMethod {
    /// Both sides grow to one outline at the parting line; the taller side's far end keeps its
    /// size. The draft adds material.
    Enlarge,
    /// The walls keep their size at the parting line and get smaller toward the far ends. The
    /// draft removes material.
    Shrink,
}

/// Draft every wall of a body away from a parting plane, on both sides, with no face picking.
/// `body_names` (with `split`) names the side on the plane's normal first, then the other.
#[derive(Debug, Deserialize, JsonSchema)]
#[schemars(deny_unknown_fields)]
pub struct PartingDraftParams {
    /// The parting plane. Each side is drafted away from it. A plane that misses the body is
    /// refused; one on a face of it (a flat-back pattern) drafts the whole body away from it.
    pub plane: PlaneParam,
    /// The draft angle, more than 0 deg and less than 45 deg.
    pub angle: AngleExpr,
    /// How the walls are drafted. Default: enlarge.
    #[serde(default)]
    pub method: Option<PartingDraftMethod>,
    /// Keep the two sides as separate bodies. Default: false (joined).
    #[serde(default)]
    pub split: Option<bool>,
    /// The body to draft, by name. Default: the only body.
    #[serde(default)]
    pub body: Option<String>,
    #[serde(flatten, deserialize_with = "feature_common")]
    pub common: FeatureCommon,
}
