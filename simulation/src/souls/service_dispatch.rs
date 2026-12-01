//! Compatibility exports for the fire service.
pub use crate::services::fire::{
    fire_apron_quote, fire_response_blocker, service_station, FireApronQuote, FireFleet,
    FireResponseBlocker, FireResponseEvent, FireResponseEventKind, FireResponseView,
    FireStationView, FireWorkTiming,
};
pub use crate::services::kernel::ServiceTripPhase;

pub(crate) use crate::services::fire::{
    advance_fire_trips, clearance_blocked, dispatch_fire, release_station, SUPPRESSION_MINUTES,
};

#[cfg(test)]
pub(crate) use crate::services::fire::cached_route_is_current;
