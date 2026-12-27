//! Render-only yard inputs for v0.17 Stage R (PI-LOTFILL-R1).
//!
//! Nothing here is registered, saved or replayed: the helpers read persisted
//! map geometry (built parcel origins, zone votes, road lane kinds) and derive
//! presentation data for the renderer. Vacant and unzoned land stays bare; a
//! missing frontage road falls back to a neutral character.

use crate::map::{LaneKind, Lot, Map, Road, RoadID, Roads, ZoneCell, ZoneGrid};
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
    /// frontage road is gone. The discriminator is the persisted *driving*-
    /// lane count alone; the persisted width is not used, because every lane
    /// kind contributes to it: a road with no driving lanes or a single one
    /// stays a narrow lane, two or three make an ordinary street, four or
    /// more an arterial.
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
    // The committed vote over the parcel's cells: unzoned land stays bare.
    // The vote commits once at least half of the cells under the OBB are
    // zoned (not a strict majority), then picks the plurality zone kind and
    // density. Rotated lots vote through the same cell-centre containment as
    // painted parcels.
    let zone = zones.lot_zone(shape)?;
    let fill = FillCharacter::of_road(roads.get(parent));
    Some(YardParcel { zone, fill })
}

/// One committed parcel's ground plate: its shape in world space and the flat
/// colour the renderer lifts above the terrain. Render-only.
#[derive(Clone, Copy, Debug)]
pub struct YardPlate {
    pub shape: OBB,
    pub color: LinearColor,
}

/// The yard plate colour of a built parcel by its use: a garden around homes up
/// to medium density, earth and gravel around industry, muted paving for
/// everything else. Paving stays below the sidewalk colour (`road_hig_col`,
/// 0.147 linear) so that a yard never outshines the street. Cosmetic only, like
/// [`FillCharacter::tint`].
pub fn yard_color(parcel: &YardParcel) -> LinearColor {
    use prototypes::{Density, ZoneKind};
    let (r, g, b) = match (parcel.zone.kind, parcel.zone.density) {
        (ZoneKind::Residential, Density::Low) => (0.070, 0.148, 0.018),
        (ZoneKind::Residential, Density::Medium) => (0.074, 0.138, 0.024),
        (ZoneKind::Residential, Density::High) => (0.128, 0.130, 0.122),
        (ZoneKind::Commercial, _) => (0.137, 0.131, 0.119),
        (ZoneKind::Office, _) => (0.126, 0.130, 0.133),
        (ZoneKind::MixedUse, _) => (0.132, 0.130, 0.122),
        (ZoneKind::Industrial, _) => (0.146, 0.110, 0.066),
    };
    LinearColor { r, g, b, a: 1.0 }
}

/// Every yard plate of the map: one per built parcel origin. A vacant lot keeps
/// its ground; the zoning overlay alone shows its zone. A development keeps the
/// colour of the use it was built for, whatever is painted over it later; other
/// buildings follow the committed zone. Ordered by plate centre so the render
/// snapshot is deterministic.
pub fn yard_plates(map: &Map, zones: &ZoneGrid) -> Vec<YardPlate> {
    let mut plates: Vec<YardPlate> = map
        .buildings()
        .iter()
        .filter_map(|(id, building)| {
            let origin = map.lot_origin(id)?;
            let parcel = match building.development() {
                Some(site) => YardParcel {
                    zone: site.zone,
                    fill: FillCharacter::of_road(map.roads().get(origin.parent_road)),
                },
                None => committed_yard(zones, map.roads(), origin.parent_road, &origin.shape)?,
            };
            Some(YardPlate {
                shape: origin.shape,
                color: yard_color(&parcel),
            })
        })
        .collect();
    plates.sort_unstable_by(|a, b| {
        let (ac, bc) = (a.shape.center(), b.shape.center());
        ac.x.total_cmp(&bc.x).then(ac.y.total_cmp(&bc.y))
    });
    plates
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::map::{
        BuildingKind, IntersectionID, LanePattern, LanePatternBuilder, Lanes, LotLayout,
        SubscriberChunkID, UpdateType,
    };
    use crate::tests::TestCtx;
    use crate::world_command::WorldCommand;
    use crate::Simulation;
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

    fn color_of(zone: ZoneCell) -> LinearColor {
        yard_color(&YardParcel {
            zone,
            fill: FillCharacter::Street,
        })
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

        // Build a growable on a lot other than the rotated one: it leaves the
        // vacant set and records a parcel origin visible through the render
        // snapshot.
        let built_lot = lots
            .iter()
            .find(|lot| lot.id != rotated.id)
            .expect("the streets must generate a lot besides the rotated one")
            .clone();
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

        // Unzoned parcels stay bare; painting commits them. Both vacant
        // inputs are retrieved through the snapshot's own lot collection, so
        // an empty snapshot lot map cannot pass these assertions.
        let vacants: Vec<_> = snap.lots().values().cloned().collect();
        let bare = vacants
            .iter()
            .find(|lot| lot.id != built_lot.id && lot.id != rotated.id)
            .expect("a third vacant lot in the snapshot");
        let rotated_lot = vacants
            .iter()
            .find(|lot| lot.id == rotated.id)
            .expect("the rotated lot is still vacant in the snapshot");
        let zones = ctx.g.read::<ZoneGrid>();
        assert!(committed_yard(&zones, snap.roads(), bare.parent, &bare.shape).is_none());

        let painted_shape = rotated_lot.shape;
        drop(zones);
        ctx.apply(&[WorldCommand::ZonePaint {
            area: painted_shape,
            kind: Some(ZoneKind::Residential),
            density: Density::Low,
        }]);
        let zones = ctx.g.read::<ZoneGrid>();
        let parcel = committed_yard(&zones, snap.roads(), rotated_lot.parent, &painted_shape)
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

    #[test]
    fn yard_plates_cover_built_parcels_only() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let lots: Vec<_> = ctx.g.map().lots().values().cloned().collect();
        assert!(lots.len() >= 3, "the street must generate several lots");

        // Paint two lots: one stays vacant, one becomes a built parcel.
        let paint = |lot: &Lot, kind| WorldCommand::ZonePaint {
            area: lot.shape,
            kind: Some(kind),
            density: Density::High,
        };
        ctx.apply(&[
            paint(&lots[0], ZoneKind::Residential),
            paint(&lots[1], ZoneKind::Commercial),
        ]);
        let building = ctx
            .g
            .map_mut()
            .place_growable(lots[1].id, BuildingKind::House)
            .expect("a house fits the painted lot");

        let map = ctx.g.map();
        let zones = ctx.g.read::<ZoneGrid>();
        assert!(map.lots().contains_key(lots[0].id));
        assert!(committed_yard(&zones, map.roads(), lots[0].parent, &lots[0].shape).is_some());
        // Neither the vacant zoned lot nor the unzoned ones change the ground.
        let plates = yard_plates(&map, &zones);
        assert_eq!(plates.len(), 1, "only the built parcel gets a plate");
        let origin = map.lot_origin(building).expect("built origin");
        assert_eq!(plates[0].shape.corners, origin.shape.corners);
    }

    #[test]
    fn yard_plate_keeps_the_use_of_its_building() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let zone = ZoneCell {
            kind: ZoneKind::Commercial,
            density: Density::Low,
        };
        let lots: Vec<_> = ctx.g.map().lots().keys().collect();
        let building = lots
            .into_iter()
            .find_map(|lot| ctx.g.place_zoned_growable(lot, zone).ok())
            .expect("a shop fits the street")
            .building;
        let shape = ctx.g.map().lot_origin(building).unwrap().shape;
        for kind in [Some(ZoneKind::Commercial), Some(ZoneKind::Residential), None] {
            ctx.apply(&[WorldCommand::ZonePaint {
                area: shape,
                kind,
                density: Density::Low,
            }]);
            let zones = ctx.g.read::<ZoneGrid>();
            let plates = yard_plates(&ctx.g.map(), &zones);
            assert_eq!(plates.len(), 1, "the shop keeps its yard over {kind:?}");
            assert_eq!(
                <[f32; 4]>::from(plates[0].color),
                <[f32; 4]>::from(color_of(zone)),
                "zoning {kind:?} must not repaint a standing shop"
            );
        }
    }

    #[test]
    fn yard_colours_follow_the_use() {
        crate::tests::init_test_simulation();
        let sidewalk = LinearColor::from(crate::colors().road_hig_col).r;
        let color = |kind, density| color_of(ZoneCell { kind, density });
        let [low, medium, high] = [Density::Low, Density::Medium, Density::High];
        for density in [low, medium] {
            let c = color(ZoneKind::Residential, density);
            assert!(c.g > c.r * 1.3 && c.r > c.b, "a garden is green: {c:?}");
        }
        let paved = [ZoneKind::Commercial, ZoneKind::Office, ZoneKind::MixedUse]
            .into_iter()
            .flat_map(|kind| [low, medium, high].map(|density| color(kind, density)))
            .chain([color(ZoneKind::Residential, high)]);
        for c in paved {
            for channel in [c.r, c.g, c.b] {
                assert!(
                    (0.6 * sidewalk..=sidewalk).contains(&channel),
                    "paving stays close to the sidewalk and never brighter: {c:?}"
                );
            }
        }
        for density in [low, medium, high] {
            let c = color(ZoneKind::Industrial, density);
            assert!(c.r > c.g && c.g > c.b, "industry stands on earth: {c:?}");
            assert!(c.r <= sidewalk, "gravel is not brighter than the sidewalk");
        }
    }

    #[test]
    fn yard_subscribers_learn_of_paint_and_lot_layout() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let lot = ctx.g.map().lots().values().next().unwrap().clone();
        let mut yard = ctx
            .g
            .map()
            .subscribers
            .subscribe(UpdateType::Yard | UpdateType::Building);

        ctx.apply(&[WorldCommand::ZonePaint {
            area: lot.shape,
            kind: Some(ZoneKind::Residential),
            density: Density::Low,
        }]);
        let chunks: Vec<_> = yard.take_updated_chunks().collect();
        assert!(
            chunks.contains(&SubscriberChunkID::new(lot.shape.center())),
            "painting must dispatch the parcel's chunk to Yard subscribers, got {chunks:?}"
        );

        ctx.apply(&[WorldCommand::SetLotLayout(LotLayout::Uniform)]);
        assert!(
            yard.take_updated_chunks().next().is_some(),
            "a lot layout change must dirty the yard subscribers"
        );
    }

    /// A paint-only undo/redo restores zone cells without touching the map;
    /// the committed-yard vote changes with the cells, so the Yard
    /// subscribers must be notified in both directions (PI-LOTFILL-R2-f item
    /// 4). Without the notify the plates stay stale until an unrelated
    /// snapshot dispatch.
    #[test]
    fn paint_undo_and_redo_notify_yard_subscribers() {
        let mut ctx = TestCtx::new();
        ctx.build_roads(&[vec3(100.0, 100.0, 0.0), vec3(400.0, 100.0, 0.0)]);
        let lot = ctx.g.map().lots().values().next().unwrap().clone();
        let mut yard = ctx.g.map().subscribers.subscribe(UpdateType::Yard);

        let tracked = |sim: &mut Simulation, commands: Vec<WorldCommand>| {
            let mut batch = crate::world_command::WorldCommands::from(commands);
            batch.track_construction(sim);
            sim.apply_commands(batch.iter());
        };
        tracked(
            &mut ctx.g,
            vec![WorldCommand::ZonePaint {
                area: lot.shape,
                kind: Some(ZoneKind::Residential),
                density: Density::Low,
            }],
        );
        yard.take_updated_chunks().count();

        tracked(&mut ctx.g, vec![WorldCommand::UndoConstruction]);
        assert!(
            yard.take_updated_chunks().next().is_some(),
            "painting undo must notify Yard subscribers about the restored cells"
        );

        tracked(&mut ctx.g, vec![WorldCommand::RedoConstruction]);
        assert!(
            yard.take_updated_chunks().next().is_some(),
            "painting redo must notify Yard subscribers about the restored cells"
        );
    }
}
