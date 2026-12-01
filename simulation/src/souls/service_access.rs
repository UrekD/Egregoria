//! Compatibility exports for fire frontage and lane access.
pub use crate::services::access::{AccessError, DirectedLaneAnchor, FireApronPreview};
pub use crate::services::fire::preview_fire_apron;

#[cfg(test)]
pub(crate) use crate::services::access::{drive_route, AccessBudget, DriveSearch};
