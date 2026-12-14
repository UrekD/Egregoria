//! Render-only yard inputs for v0.17 Stage R (PI-LOTFILL-R1).
//!
//! Nothing here is registered, saved or replayed: the helpers read persisted
//! map geometry (vacant lots, built parcel origins, zone votes, road width and
//! lane kinds) and derive presentation data for the renderer. Unzoned land
//! stays bare; a missing frontage road falls back to a neutral character.

use crate::map::{LaneKind, Road, RoadID, Roads, ZoneCell, ZoneGrid};
use geom::{LinearColor, OBB};

/// Cosmetic fill character derived from a frontage road's persisted width and
/// lane kinds. Purely presentational: it never feeds back into the simulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FillCharacter {
    /// The frontage road is missing (dangling parent): neutral fallback.
    Fallback,
    /// Narrow local lane: greener, smaller coverage.
    Lane,
    /// Ordinary street: desaturated green-grey.
    Street,
    /// Wide arterial: cement tint, larger coverage.
    Arterial,
}

impl FillCharacter {
    /// Derive the character from the persisted road, falling back when the
    /// frontage road is gone. The discriminator is the persisted driving-lane
    /// count (the persisted width follows it): a road with no driving lanes
    /// or a single one stays a narrow lane, two or three make an ordinary
    /// street, four or more an arterial.
    pub fn of_road(road: Option<&Road>) -> Self {
        let Some(road) = road else {
            return Self::Fallback;
        };
        let driving = road
            .lanes_iter()
            .filter(|(_, kind)| *kind == LaneKind::Driving)
            .count();
        match driving {
            0..=1 => Self::Lane,
            2..=3 => Self::Street,
            _ => Self::Arterial,
        }
    }

    /// Flat yard tint for the character. Cosmetic only: desaturated
    /// green-grey for lanes and streets, cement for arterials, neutral for
    /// the missing-road fallback.
    pub fn tint(self) -> LinearColor {
        match self {
            Self::Fallback => LinearColor { r: 0.50, g: 0.50, b: 0.50, a: 1.0 },
            Self::Lane => LinearColor { r: 0.44, g: 0.50, b: 0.42, a: 1.0 },
            Self::Street => LinearColor { r: 0.52, g: 0.55, b: 0.47, a: 1.0 },
            Self::Arterial => LinearColor { r: 0.58, g: 0.57, b: 0.54, a: 1.0 },
        }
    }
}

/// A parcel's committed zone plus its road-derived fill character.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YardParcel {
    pub zone: ZoneCell,
    pub fill: FillCharacter,
}

/// Committed-yard input for one parcel: a vacant lot's shape or a built
/// parcel's origin OBB. Returns `None` when the parcel is unzoned, so the
/// renderer leaves it bare.
pub fn committed_yard(
    zones: &ZoneGrid,
    roads: &Roads,
    parent: RoadID,
    shape: &OBB,
) -> Option<YardParcel> {
    // The committed vote over the parcel's cells: unzoned land (no majority
    // of zoned cells under the OBB) stays bare. Rotated lots vote through the
    // same cell-centre containment as painted parcels.
    let zone = zones.lot_zone(shape)?;
    let fill = FillCharacter::of_road(roads.get(parent));
    Some(YardParcel { zone, fill })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{BuildingKind, IntersectionID, LanePattern, LanePatternBuilder, Lanes};
    use crate::tests::TestCtx;
    use crate::world_command::WorldCommand;
    use geom::{vec2, vec3, PolyLine3, Vec2, OBB};
    use prototypes::{Density, ZoneKind};

    const SQRT2_INV: f32 = std::f32::consts::FRAC_1_SQRT_2;

    fn road_with(roads: &mut Roads, lanes: &mut Lanes, pattern: &LanePattern) -> RoadID {
        let points = PolyLine3::new(vec![vec3(0.0, 0.0, 0.0), vec3(40.0, 0.0, 0.0)]);
        let id = Road::insert_profile(
            roads,
            IntersectionID::default(),
            IntersectionID::default(),
            points,
            pattern.width(),
            false,
        );
        roads[id].make_lanes(pattern, lanes);
        id
    }

    #[test]
    fn fill_character_missing_road_is_fallback() {
        assert_eq!(FillCharacter::of_road(None), FillCharacter::Fallback);
    }

    #[test]
    fn fill_character_from_persisted_width_and_lane_kinds() {
        let mut roads = Roads::default();
        let mut lanes = Lanes::default();
        let two_way = road_with(
            &mut roads,
            &mut lanes,
            &LanePatternBuilder::default().build(),
        );
        assert_eq!(
            FillCharacter::of_road(roads.get(two_way)),
            FillCharacter::Street,
            "one driving lane per side is an ordinary street"
        );
        let arterial = road_with(
            &mut roads,
            &mut lanes,
            &LanePatternBuilder::default().n_lanes(2).build(),
        );
        assert_eq!(
            FillCharacter::of_road(roads.get(arterial)),
            FillCharacter::Arterial,
            "four driving lanes make an arterial"
        );
        let local = road_with(
            &mut roads,
            &mut lanes,
            &LanePatternBuilder::local_one_way(false).build(),
        );
        assert_eq!(
            FillCharacter::of_road(roads.get(local)),
            FillCharacter::Lane,
            "a single driving lane stays a narrow lane"
        );
        let walking = LanePattern {
            lanes_forward: vec![(LaneKind::Walking, 1.4)],
            lanes_backward: Vec::new(),
            local_one_way: false,
        };
        let footway = road_with(&mut roads, &mut lanes, &walking);
        assert_eq!(
            FillCharacter::of_road(roads.get(footway)),
            FillCharacter::Lane,
            "lane-less footways are the narrowest character"
        );
    }

    #[test]
    fn fill_character_tints_are_distinct() {
        let rgba = |c: LinearColor| (c.r, c.g, c.b, c.a);
        let tints = [
            rgba(FillCharacter::Fallback.tint()),
            rgba(FillCharacter::Lane.tint()),
            rgba(FillCharacter::Street.tint()),
            rgba(FillCharacter::Arterial.tint()),
        ];
        for (i, a) in tints.iter().enumerate() {
            for (j, b) in tints.iter().enumerate() {
                if i != j {
                    assert_ne!(a, b, "tints must stay distinguishable");
                }
            }
        }
    }

    #[test]
    fn yard_parcel_unzoned_is_none_and_rotated_zoned_lots_commit() {
        let mut grid = ZoneGrid::default();
        // Paint a 64 m square around the origin.
        grid.paint(
            OBB::new(vec2(0.0, 0.0), Vec2::X, 64.0, 64.0),
            Some(ZoneKind::Residential),
            Density::Low,
        );
        let roads = Roads::default();
        let missing = RoadID::default();

        // Unzoned land stays bare.
        let bare = OBB::new(vec2(200.0, 200.0), Vec2::X, 30.0, 30.0);
        assert!(committed_yard(&grid, &roads, missing, &bare).is_none());

        // A 45-degree rotated lot inside the painted square still commits.
        let rotated = OBB::new(vec2(0.0, 0.0), vec2(SQRT2_INV, SQRT2_INV), 20.0, 20.0);
        let parcel = committed_yard(&grid, &roads, missing, &rotated)
            .expect("a rotated lot over painted cells commits");
        assert_eq!(
            parcel.zone,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low
            }
        );
        assert_eq!(parcel.fill, FillCharacter::Fallback);
    }

    #[test]
    fn render_map_exposes_vacant_lots_and_built_parcel_origins() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        // A diagonal street produces rotated lots.
        ctx.build_roads(&[vec3(100.0, 300.0, 0.0), vec3(250.0, 450.0, 0.0)]);

        let lots: Vec<_> = ctx.g.map().lots().values().cloned().collect();
        assert!(lots.len() >= 3, "the streets must generate lots");
        let rotated = lots
            .iter()
            .find(|lot| {
                // An axis-aligned lot has one axis on X or Y; a diagonal street
                // tilts both axes off the grid. OBB::axis() is extent-scaled,
                // so normalize before measuring.
                let a = lot.shape.axis()[0].normalize();
                a.dot(Vec2::X).abs() < 0.9 && a.dot(Vec2::Y).abs() < 0.9
            })
            .expect("the diagonal street must generate a rotated lot");

        // Build a growable on one lot: it leaves the vacant set and records a
        // parcel origin visible through the render snapshot.
        let built_lot = lots[0].clone();
        let building = ctx
            .g
            .map_mut()
            .place_growable(built_lot.id, BuildingKind::House)
            .expect("a house fits the fresh street");
        let snap = ctx.g.map().render_snapshot();
        assert!(
            !snap.lots().contains_key(built_lot.id),
            "a built parcel is no longer vacant"
        );
        let origin = snap
            .lot_origin(building)
            .expect("the built parcel origin reaches the renderer");
        let (direct_parent, direct_shape) = {
            let map = ctx.g.map();
            let built = map.lot_origin(building).unwrap();
            (built.parent_road, built.shape)
        };
        assert_eq!(origin.parent_road, direct_parent);
        assert_eq!(origin.shape.corners, direct_shape.corners);

        // Unzoned parcels stay bare; painting commits them.
        let zones = ctx.g.read::<ZoneGrid>();
        let bare = lots
            .iter()
            .find(|lot| lot.id != built_lot.id && lot.id != rotated.id)
            .expect("a third vacant lot");
        assert!(committed_yard(&zones, snap.roads(), bare.parent, &bare.shape).is_none());

        let painted_shape = rotated.shape;
        drop(zones);
        ctx.apply(&[WorldCommand::ZonePaint {
            area: painted_shape,
            kind: Some(ZoneKind::Residential),
            density: Density::Low,
        }]);
        let zones = ctx.g.read::<ZoneGrid>();
        let parcel = committed_yard(&zones, snap.roads(), rotated.parent, &painted_shape)
            .expect("a painted rotated lot commits");
        assert_eq!(
            parcel.zone,
            ZoneCell {
                kind: ZoneKind::Residential,
                density: Density::Low
            }
        );
        assert_ne!(parcel.fill, FillCharacter::Fallback);
    }
}
