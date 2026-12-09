//! Props the player bulldozed off a placed building's lot (MODELS-7).
//!
//! The renderer instances the props of a building model from the empties of its glTF; the simulation
//! does not know them. It only keeps which ones the player removed, as (building, model, name):
//! `model` is the manifest name of the building's model and `name` the full empty name
//! (`prop_<kind>_NN`, the NN repeats across kinds). Removal is cosmetic and changes nothing else.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use serde::{Deserialize, Serialize};

use crate::map::BuildingID;

/// Longest model name or prop name a command or a save may carry.
pub const MAX_PROP_NAME_LEN: usize = 64;
/// Most props one building can have removed: more than any model has empties.
pub const MAX_REMOVED_PER_BUILDING: usize = 512;
/// Most buildings that can hold removed props: a save with more is refused, so a write stops
/// there too.
pub const MAX_BUILDINGS_WITH_REMOVED_PROPS: usize = 262_144;

/// The props removed from one building, valid for one building model.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct RemovedSet {
    pub model: String,
    pub names: BTreeSet<String>,
}

#[derive(Debug, Default, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(
    try_from = "BTreeMap<BuildingID, RemovedSet>",
    into = "BTreeMap<BuildingID, RemovedSet>"
)]
pub struct RemovedProps {
    /// Shared copy-on-write: the renderer keeps the set a frame was built with.
    by_building: Arc<BTreeMap<BuildingID, RemovedSet>>,
}

impl From<RemovedProps> for BTreeMap<BuildingID, RemovedSet> {
    fn from(props: RemovedProps) -> Self {
        Arc::unwrap_or_clone(props.by_building)
    }
}

impl TryFrom<BTreeMap<BuildingID, RemovedSet>> for RemovedProps {
    type Error = String;

    fn try_from(by_building: BTreeMap<BuildingID, RemovedSet>) -> Result<Self, String> {
        if by_building.len() > MAX_BUILDINGS_WITH_REMOVED_PROPS {
            return Err("too many buildings with removed props".into());
        }
        for set in by_building.values() {
            if !RemovedProps::valid_model(&set.model)
                || set.names.is_empty()
                || set.names.len() > MAX_REMOVED_PER_BUILDING
                || !set.names.iter().all(|name| RemovedProps::valid_name(name))
            {
                return Err("invalid removed prop set".into());
            }
        }
        Ok(Self {
            by_building: Arc::new(by_building),
        })
    }
}

impl RemovedProps {
    /// A manifest model name: `office_high`, `house_2`.
    pub fn valid_model(model: &str) -> bool {
        !model.is_empty()
            && model.len() <= MAX_PROP_NAME_LEN
            && model
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-' | b'.'))
    }

    /// A full prop empty name: `prop_bench_01`.
    pub fn valid_name(name: &str) -> bool {
        name.len() <= MAX_PROP_NAME_LEN
            && name.len() > "prop_".len()
            && name.starts_with("prop_")
            && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
    }

    /// Marks `name` of `building` drawn from `model` as removed. Returns false if nothing changed
    /// (already removed, invalid name, the building's set is full, too many buildings hold
    /// removed props, or the building's stored set is for another model: a command built against
    /// a model the building no longer has must not wipe the removals of the current one, so the
    /// stale set stays until `restore`).
    pub fn remove(&mut self, building: BuildingID, model: &str, name: &str) -> bool {
        if !Self::valid_model(model) || !Self::valid_name(name) {
            return false;
        }
        if !self.by_building.contains_key(&building)
            && self.by_building.len() >= MAX_BUILDINGS_WITH_REMOVED_PROPS
        {
            return false;
        }
        if self.is_stale(building, model) {
            return false;
        }
        let set = Arc::make_mut(&mut self.by_building)
            .entry(building)
            .or_insert_with(|| RemovedSet {
                model: model.to_owned(),
                names: BTreeSet::new(),
            });
        set.names.len() < MAX_REMOVED_PER_BUILDING && set.names.insert(name.to_owned())
    }

    /// Brings back every removed prop of `building`. Returns how many there were.
    pub fn restore(&mut self, building: BuildingID) -> usize {
        if !self.by_building.contains_key(&building) {
            return 0;
        }
        Arc::make_mut(&mut self.by_building)
            .remove(&building)
            .map_or(0, |set| set.names.len())
    }

    /// The stored set of `building`, whatever its model: what an undo puts back.
    pub(crate) fn set_of(&self, building: BuildingID) -> Option<&RemovedSet> {
        self.by_building.get(&building)
    }

    /// Puts `set` back as the whole entry of `building`: the undo of a removal or a restore.
    pub(crate) fn replace(&mut self, building: BuildingID, set: Option<RemovedSet>) {
        if self.by_building.contains_key(&building) || set.is_some() {
            let by_building = Arc::make_mut(&mut self.by_building);
            match set {
                Some(set) => by_building.insert(building, set),
                None => by_building.remove(&building),
            };
        }
    }

    /// Drops the entry of a building that is gone.
    pub fn forget(&mut self, building: BuildingID) {
        if self.by_building.contains_key(&building) {
            Arc::make_mut(&mut self.by_building).remove(&building);
        }
    }

    /// The removed prop names of `building` while it is drawn from `model`; an entry stored for
    /// another model is inert.
    pub fn names(&self, building: BuildingID, model: &str) -> Option<&BTreeSet<String>> {
        self.by_building
            .get(&building)
            .filter(|set| set.model == model)
            .map(|set| &set.names)
    }

    /// Whether `building` holds removed props of another model than `model`.
    pub fn is_stale(&self, building: BuildingID, model: &str) -> bool {
        self.by_building
            .get(&building)
            .is_some_and(|set| set.model != model)
    }

    pub fn is_removed(&self, building: BuildingID, model: &str, name: &str) -> bool {
        self.names(building, model)
            .is_some_and(|names| names.contains(name))
    }

    /// How many props of `building` are removed while it is drawn from `model`.
    pub fn count(&self, building: BuildingID, model: &str) -> usize {
        self.names(building, model).map_or(0, BTreeSet::len)
    }

    pub fn buildings(&self) -> impl Iterator<Item = BuildingID> + '_ {
        self.by_building.keys().copied()
    }

    /// Whether both are the very same set (a clone nothing has touched since): a cheap way to
    /// tell that a renderer holding a clone has nothing to catch up on.
    pub fn is_same_set(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.by_building, &other.by_building)
    }

    pub fn is_empty(&self) -> bool {
        self.by_building.is_empty()
    }
}
