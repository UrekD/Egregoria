use std::collections::{BTreeMap, BTreeSet};

use prototypes::{Money, TICKS_PER_REALTIME_SECOND};
use serde::de::{Error, SeqAccess, Visitor};
use serde::{Deserialize, Deserializer, Serialize};

use super::{bounded_map, LineID, RailTransit, StopID, Transit};
use crate::transportation::tram_grant::TramGrants;

pub(crate) const TRAM_ENABLED: bool = false;
pub const MAX_TRAM_STOPS: usize = 256;
pub const MAX_TRAM_LINES: usize = 64;
pub const MAX_TRAM_RUNS: usize = MAX_TRAM_LINES * 10;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ServiceMode {
    Bus,
    Tram,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineMode {
    Bus,
    Tram,
    Rail,
}

#[derive(Clone, Copy, Debug)]
pub struct ModeSpec {
    pub capacity: u16,
    pub speed: f32,
    pub dwell_ticks: u64,
    pub purchase: Money,
    pub upkeep_per_day: Money,
    pub max_fleet: u8,
}

impl ServiceMode {
    pub const fn spec(self) -> ModeSpec {
        match self {
            Self::Bus => ModeSpec {
                capacity: 40,
                speed: 8.0,
                dwell_ticks: 3 * TICKS_PER_REALTIME_SECOND,
                purchase: Money::ZERO,
                upkeep_per_day: Money::new_bucks(25),
                max_fleet: 10,
            },
            Self::Tram => ModeSpec {
                capacity: 90,
                speed: 10.5,
                dwell_ticks: 5 * TICKS_PER_REALTIME_SECOND,
                purchase: Money::new_bucks(600),
                upkeep_per_day: Money::new_bucks(60),
                max_fleet: 10,
            },
        }
    }

    pub fn estimate_speed(self) -> f32 {
        self.spec().speed
    }
}

#[derive(Clone, Default, Serialize, Deserialize)]
pub struct TramTransit {
    #[serde(deserialize_with = "bounded_stop_set")]
    pub stops: BTreeSet<StopID>,
    pub tram_pending: u64,
    #[serde(deserialize_with = "bounded_map::<_, _, _, MAX_TRAM_LINES>")]
    pub spawn_retry: BTreeMap<LineID, u64>,
    pub grants: TramGrants,
}

impl TramTransit {
    pub fn is_empty(&self) -> bool {
        self.stops.is_empty()
            && self.tram_pending == 0
            && self.spawn_retry.is_empty()
            && self.grants.is_empty()
    }
}

impl Transit {
    pub fn line_mode(&self, tram: &TramTransit, rail: &RailTransit, line: LineID) -> LineMode {
        if rail.lines.contains_key(&line) {
            LineMode::Rail
        } else if self
            .lines
            .get(line)
            .is_some_and(|line| line.stops.iter().any(|stop| tram.stops.contains(stop)))
        {
            LineMode::Tram
        } else {
            LineMode::Bus
        }
    }
}

fn bounded_stop_set<'de, D: Deserializer<'de>>(
    deserializer: D,
) -> Result<BTreeSet<StopID>, D::Error> {
    struct Stops;

    impl<'de> Visitor<'de> for Stops {
        type Value = BTreeSet<StopID>;

        fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
            write!(f, "a set of at most {MAX_TRAM_STOPS} distinct tram stops")
        }

        fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Self::Value, A::Error> {
            let mut stops = BTreeSet::new();
            if seq.size_hint().is_some_and(|len| len > MAX_TRAM_STOPS) {
                return Err(A::Error::custom("too many tram stops"));
            }
            while let Some(stop) = seq.next_element()? {
                if stops.len() == MAX_TRAM_STOPS || !stops.insert(stop) {
                    return Err(A::Error::custom("too many or duplicate tram stops"));
                }
            }
            Ok(stops)
        }
    }

    deserializer.deserialize_seq(Stops)
}
