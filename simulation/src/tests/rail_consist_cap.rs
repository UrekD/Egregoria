use super::TestCtx;
use crate::map_dynamic::transit::RailSchedule;
use crate::world_command::{CommandOutcomes, Rejection};
use crate::WorldCommand;
use prototypes::RollingStockID;

/// A passenger consist of `n` vehicles: one locomotive plus `n - 1` coaches.
fn consist(n: usize) -> Vec<RollingStockID> {
    let mut wagons = vec![RollingStockID::new("locomotive")];
    for _ in 1..n {
        wagons.push(RollingStockID::new("passenger-wagon"));
    }
    wagons
}

fn create_line(test: &mut TestCtx, n: usize) {
    test.apply(&[WorldCommand::TransitCreateRailLine {
        calls: vec![],
        consist: consist(n),
        schedule: RailSchedule::default(),
    }]);
}

/// The consist length is bounded at command decode; a consist over the cap must
/// be rejected before the handler ever sees it.
#[test]
fn rail_line_rejects_consists_over_the_cap() {
    let mut test = TestCtx::new_fast();
    create_line(&mut test, 13);
    assert_eq!(
        test.g.read::<CommandOutcomes>().last,
        [("TransitCreateRailLine", Rejection::InvalidCommandEncoding)]
    );
}

/// Consists within the cap must decode and clear the fleet-spec gate; a bare
/// map may reject them later (loop validation) or accept them, but never as an
/// encoding or train rejection.
#[test]
fn rail_line_accepts_consists_within_the_cap() {
    let mut test = TestCtx::new_fast();
    // n = the cap exactly (12), so the accepted/rejected pair pins the cap
    // instead of a range below it.
    create_line(&mut test, 12);
    let last = test.g.read::<CommandOutcomes>().last.to_vec();
    assert_ne!(
        last,
        [("TransitCreateRailLine", Rejection::InvalidCommandEncoding)]
    );
    assert_ne!(last, [("TransitCreateRailLine", Rejection::InvalidTrain)]);
}
