//! Dispatch entry points for the service fleets.
pub use crate::services::fire::{
    fire_apron_quote, fire_response_blocker, service_station, FireApronQuote, FireFleet,
    FireResponseBlocker, FireResponseEvent, FireResponseEventKind, FireResponseView,
    FireStationView, FireWorkTiming,
};
pub use crate::services::health::{commission_ambulances, AmbulanceTrip, HealthFleet};
pub use crate::services::kernel::ServiceTripPhase;
pub(crate) use crate::services::health::{
    ambulance_vehicle_dropped, commission_new as commission_new_clinic, reconcile_ambulances,
};

pub(crate) use crate::services::fire::{
    advance_fire_trips, dispatch_fire, release_station, SUPPRESSION_MINUTES,
};

#[cfg(test)]
pub(crate) use crate::services::fire::cached_route_is_current;

// Ported from the pre-split monolith (INT-C1): construction-era station history,
// relocation and edited-truck recovery live in services/fire now.
pub(crate) use crate::services::fire::{
    commissioned_apron, commission, recover_edited_truck, release_apron_claims, relocate_station,
};

pub(crate) fn clearance_blocked(sim: &crate::Simulation, site: crate::map::BuildingID) -> bool {
    !sim.read::<HealthFleet>().is_commissioned(site)
        && crate::services::fire::clearance_blocked(sim, site)
}
