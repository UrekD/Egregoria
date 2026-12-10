use crate::map::districts::{DistrictMeter, Districts, PreparedDistrictEdit};
use crate::map::{LaneKind, LanePattern, MAX_ZONE_AREA};
use crate::world_command::{Rejection, WorldCommand};
use crate::{BuildingKind, Simulation};
use geom::Vec3;
use prototypes::{try_prototype, Money};
use serde::{Deserialize, Serialize};

/// The government represents the player.
#[derive(Serialize, Deserialize)]
pub struct Government {
    pub money: Money,
}

impl Default for Government {
    fn default() -> Self {
        Self {
            money: Money::new_bucks(150_000),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RoadConstructionCost {
    pub setup: Money,
    pub lanes: Money,
}

impl RoadConstructionCost {
    pub fn total(self) -> Money {
        self.setup + self.lanes
    }
}

impl Government {
    pub fn action_cost(action: &WorldCommand, sim: &Simulation) -> Money {
        Self::checked_action_cost(action, sim).unwrap_or(Money::MAX)
    }

    pub(crate) fn checked_action_cost(action: &WorldCommand, sim: &Simulation) -> Option<Money> {
        match action {
            WorldCommand::DistrictCreate { .. }
            | WorldCommand::DistrictPaint { .. }
            | WorldCommand::DistrictSetPolicy { .. }
            | WorldCommand::DistrictEdit { .. }
            | WorldCommand::DistrictRemove { .. } => {
                Self::quote_district_edit(action, sim).ok()
            }
            WorldCommand::MapMakeWalkingPath { .. } => {
                action.preview(sim).ok().map(|quote| quote.cost)
            }
            WorldCommand::MapPlaceParkingLot { draft, .. } => Some(draft.cost()),
            WorldCommand::MapBuildHouse(_) => Self::checked_bucks(100),
            WorldCommand::SpawnTrain { wagons, .. } => {
                let count = i64::try_from(wagons.len()).ok()?;
                Self::checked_bucks(count.checked_mul(100)?.checked_add(1000)?)
            }
            WorldCommand::MapMakeConnection { from, to, pat, .. } => {
                let map = sim.map();
                let from = map.resolve_connection_endpoint(*from)?;
                let to = map.resolve_connection_endpoint(*to)?;
                Self::connection_cost(from.pos, to.pos, pat)
            }
            WorldCommand::UpdateZone { building, zone } => {
                let m = sim.map();
                let b = m.get(*building)?;
                let proto = try_prototype(b.kind.as_goods_company()?)?;
                let description = proto.zone.as_ref()?;
                let old_area = b.zone.as_ref()?.area;
                let new_area = zone.validated_area()?;
                Self::zone_cost(description.price_per_area, new_area - old_area)
            }
            WorldCommand::MapMakeMultipleConnections(projects, links) => {
                let map = sim.map();
                let total = links.iter().try_fold(0i64, |total, (from, to, _, pat)| {
                    let from = map.resolve_connection_endpoint(*projects.get(*from)?)?;
                    let to = map.resolve_connection_endpoint(*projects.get(*to)?)?;
                    let cost = Self::connection_cost(from.pos, to.pos, pat)?;
                    total.checked_add(cost.inner())
                })?;
                Some(Money::new_inner(total))
            }
            WorldCommand::MapBuildSpecialBuilding { kind, zone, .. } => match *kind {
                BuildingKind::GoodsCompany(id) => {
                    let proto = try_prototype(id)?;
                    let mut price = proto.price.inner();
                    if let Some(description) = &proto.zone {
                        let area = zone.as_ref()?.validated_area()?;
                        price = price.checked_add(
                            Self::zone_cost(description.price_per_area, area)?.inner(),
                        )?;
                    }
                    Some(Money::new_inner(price))
                }
                _ => Self::special_building_price(*kind),
            },
            _ => Some(Money::ZERO),
        }
    }

    /// Price a staged district edit against the current map and districts.
    pub fn quote_district_edit(action: &WorldCommand, sim: &Simulation) -> Result<Money, Rejection> {
        Self::prepare_district_edit(action, sim, &mut DistrictMeter::default())
            .map(|edit| edit.cost())
    }

    pub(crate) fn prepare_district_edit(
        action: &WorldCommand,
        sim: &Simulation,
        meter: &mut DistrictMeter,
    ) -> Result<PreparedDistrictEdit, Rejection> {
        let districts = sim.read::<Districts>();
        match action {
            WorldCommand::DistrictCreate { name, color } => districts.quote_create(name, *color),
            WorldCommand::DistrictPaint { area, district } => {
                let paint = districts.prepare_paint(&sim.map(), area, *district, meter)?;
                Ok(PreparedDistrictEdit::Paint(*district, paint))
            }
            WorldCommand::DistrictSetPolicy { id, policy } => districts.quote_policy(*id, *policy),
            WorldCommand::DistrictEdit { id, name, color } => districts.quote_edit(*id, name, *color),
            WorldCommand::DistrictRemove { id } => districts.quote_remove(*id),
            _ => Err(Rejection::MutationFailed),
        }
    }

    pub(crate) fn special_building_price(kind: BuildingKind) -> Option<Money> {
        match kind {
            BuildingKind::GoodsCompany(id) => Some(try_prototype(id)?.price),
            BuildingKind::RailFreightStation(id) => Some(try_prototype(id)?.price),
            BuildingKind::TrainStation => Some(Money::new_bucks(1000)),
            _ => Some(Money::ZERO),
        }
    }

    pub(crate) fn connection_cost(p1: Vec3, p2: Vec3, pat: &LanePattern) -> Option<Money> {
        Self::connection_cost_at_length(p1.distance(p2), pat)
    }

    pub(crate) fn connection_cost_at_length(dist: f32, pat: &LanePattern) -> Option<Money> {
        Self::connection_cost_breakdown(dist, pat).map(RoadConstructionCost::total)
    }

    pub(crate) fn connection_cost_breakdown(
        dist: f32,
        pat: &LanePattern,
    ) -> Option<RoadConstructionCost> {
        Self::lane_cost_breakdown(dist, Self::lane_cost_units(pat.lanes().map(|(kind, _, _)| kind))?)
    }

    pub(crate) fn lane_cost_units(lanes: impl Iterator<Item = LaneKind>) -> Option<usize> {
        const TRAM_LANE_COST_FACTOR: usize = 4;
        lanes.into_iter().try_fold(0usize, |total, kind| {
            let weight = if kind == LaneKind::Tram {
                TRAM_LANE_COST_FACTOR
            } else {
                1
            };
            total.checked_add(weight)
        })
    }

    /// Net charge of a curb edit: the gross of the added lanes less the refund for the displaced
    /// curb bays. A refund larger than the gross (a pattern displacing pricier curb than the
    /// track adds) charges nothing — there is nothing to bill, and that is not a cost overflow.
    pub(crate) fn net_curb_edit_cost(gross: Money, refund: Money) -> Money {
        Money::new_inner(gross.inner().saturating_sub(refund.inner()).max(0))
    }

    /// Laying `lanes` lanes along `dist` metres: a new road pays for every lane, an existing road
    /// that gains curb lanes pays for the added ones.
    pub(crate) fn lane_edit_cost(dist: f32, lanes: usize) -> Option<Money> {
        Self::lane_cost_breakdown(dist, lanes).map(RoadConstructionCost::total)
    }

    fn lane_cost_breakdown(dist: f32, lanes: usize) -> Option<RoadConstructionCost> {
        let units = 0.03 * dist;
        if !units.is_finite() || units >= i64::MAX as f32 {
            return None;
        }
        let lanes =
            Self::checked_bucks(((units as i64).max(1)).checked_mul(i64::try_from(lanes).ok()?)?)?;
        let setup = Money::new_bucks(50);
        setup.inner().checked_add(lanes.inner())?;
        Some(RoadConstructionCost { setup, lanes })
    }

    fn zone_cost(price: Money, area: f32) -> Option<Money> {
        if !area.is_finite() {
            return None;
        }
        let raw = i128::from(area as i64) * i128::from(price.inner()) / MAX_ZONE_AREA as i128;
        Some(Money::new_inner(i64::try_from(raw).ok()?))
    }

    fn checked_bucks(bucks: i64) -> Option<Money> {
        Some(Money::new_inner(
            bucks.checked_mul(Money::new_bucks(1).inner())?,
        ))
    }
}
