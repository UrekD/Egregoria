use std::collections::BTreeMap;

use geom::Vec3;
use serde::{Deserialize, Serialize};

use crate::map::{IntersectionID, TurnID};
use crate::map_dynamic::transit::{bounded_map, MAX_TRAM_RUNS};
use crate::VehicleID;

use super::tram_footprint::Footprint;

const MAX_TRAM_CLAIMS: usize = 2 * MAX_TRAM_RUNS;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ClaimState {
    Pending,
    Active,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Claim {
    pub tram: VehicleID,
    pub junction: IntersectionID,
    pub turn: TurnID,
    pub state: ClaimState,
    pub since: u64,
}

/// Derived poses along the approach, turn, and exit through tail clearance.
pub struct Sweep {
    pub poses: Vec<(Vec3, Footprint)>,
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct TramGrants {
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_TRAM_CLAIMS>")]
    claims: BTreeMap<(VehicleID, IntersectionID), Claim>,
}

impl TramGrants {
    pub fn is_empty(&self) -> bool {
        self.claims.is_empty()
    }
}
