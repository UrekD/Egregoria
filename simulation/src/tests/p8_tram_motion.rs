use super::*;
use crate::tests::init_test_simulation;

#[test]
fn tram_and_bus_draw_the_same_rng_but_tram_speed_is_fixed() {
    init_test_simulation();
    let bus = Simulation::new_authored_flat(2, 6042).unwrap();
    let tram = Simulation::new_authored_flat(2, 6042).unwrap();
    let mut bus_rng = bus.write::<RandProvider>();
    let mut tram_rng = tram.write::<RandProvider>();
    let bus = Vehicle::with_state(
        VehicleKind::Bus,
        VehicleState::Driving,
        Color::WHITE,
        &mut bus_rng,
    );
    let tram = Vehicle::with_state(
        VehicleKind::Tram,
        VehicleState::Driving,
        Color::WHITE,
        &mut tram_rng,
    );
    assert_eq!(bus_rng.next_f32(), tram_rng.next_f32());
    assert_ne!(bus.max_speed_multiplier, 1.0);
    assert_eq!(tram.max_speed_multiplier, 1.0);
}

#[test]
fn tram_uses_its_own_acceleration_and_braking() {
    assert_eq!(VehicleKind::Tram.width(), 3.0);
    assert_eq!(VehicleKind::Tram.min_turning_radius(), 14.0);
    assert_eq!(VehicleKind::Tram.acceleration(), 1.1);
    assert_eq!(VehicleKind::Tram.deceleration(), 2.4);
}
