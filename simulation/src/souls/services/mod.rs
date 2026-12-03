pub mod access;
pub mod claims;
pub mod demand;
pub mod fire;
pub mod garbage;
pub mod health;
pub mod kernel;

use crate::Simulation;

use claims::{ClaimRegistry, ClaimSet};
use fire::FireFleet;

pub(crate) fn init(sim: &mut Simulation) {
    let registry = ClaimRegistry::default();
    sim.write::<FireFleet>()
        .set_claim_registry(registry.clone());
    sim.resources.insert(registry);
}

pub(crate) fn restore_services(sim: &Simulation) -> Result<(), &'static str> {
    let mut claims = ClaimSet::default();
    let indexes = sim.read::<FireFleet>().collect_claims(sim, &mut claims)?;
    sim.read::<garbage::GarbageFleet>().collect_claims(sim, &mut claims)?;
    sim.write::<health::Conditions>().restore(sim, &mut claims)?;
    claims.restore(sim)?;
    sim.write::<garbage::GarbageFleet>().restore_indexes(sim);
    let mut fire = sim.write::<FireFleet>();
    fire.set_claim_registry(sim.read::<ClaimRegistry>().clone());
    fire.restore_indexes(sim, indexes);
    Ok(())
}
